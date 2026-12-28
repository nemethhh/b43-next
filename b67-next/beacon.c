// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom 802.11ax wireless driver
  Beacons: a template for each BSS

  Moved out of main.c; the code and its copyright are main.c's:

  Copyright (c) 2005 Martin Langer <martin-langer@gmx.de>
  Copyright (c) 2005 Stefano Brivio <stefano.brivio@polimi.it>
  Copyright (c) 2005-2009 Michael Buesch <m@bues.ch>
  Copyright (c) 2005 Danny van Dyk <kugelfang@gentoo.org>
  Copyright (c) 2005 Andreas Jaggi <andreas.jaggi@waterwave.ch>
  Copyright (c) 2010-2011 Rafał Miłecki <zajec5@gmail.com>
  Copyright (c) 2026 Alessio Ferri <alessio.ferri.3012@gmail.com>
  Copyright (c) 2026 Andreas Wendleder <andreas.wendleder@proton.me>
  Copyright (c) 2026 Ville Takio <ville+git@takio.fi>

*/

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/ieee80211.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/mac80211.h>

#include "b67.h"
#include "main.h"
#include "beacon.h"
#include "phy_common.h"
#include "xmit.h"
#include "phy_ax.h"
#include "plcp.h"
#include "txrec.h"

/*
 * The 802.11ax cores of the BCA SoCs
 *
 * The microcode sends the beacon from a template, at the time the TSF timer
 * has for it, with the TSF, the sequence number, the DTIM count and the group
 * bit of the TIM element filled in. The template is written in the interrupt
 * that comes 5 ms before a beacon with a DTIM. Each BSS has a template and
 * shared memory words of its own, by an index that is the low nibble of the
 * BSSID.
 */

#define B67_TPL(idx)			(0x0200 + B67_TPL_SIZE * (idx))

#define B67_SHM_SH_BEACUS		0x002C	/* Air time of a beacon, in us */
#define B67_SHM_SH_TPL_LEN(idx)		(0x0160 + 2 * (idx))
#define B67_SHM_SH_BEACPWR		0x0190	/* Of the beacon's rate, twice */
#define B67_SHM_SH_TXLMT		0x0300	/* Retry limits, a word a queue */
#define  B67_TXLMT			0x2637	/* Long 6 and 2, short 7 and 3 */
#define B67_SHM_SH_BSS_ADDR		0x0308	/* Three halfwords */
#define B67_SHM_SH_N_BSS		0x030E
#define B67_SHM_SH_BSS_MASK		0x0314	/* Inferred */
#define B67_SHM_SH_UNK_31A		0x031A
#define  B67_UNK_31A			0x1388	/* Before a BSS (ap.md 3.1) */
#define B67_SHM_SH_N_BSS2		0x0320
#define B67_SHM_SH_GROUP		0x0322	/* A bit a BSS with group frames */
#define B67_SHM_SH_TPL_END		0x0324	/* Inferred */
#define B67_SHM_SH_MCASTCOOKIE(idx)	(0x0348 + 2 * (idx))
#define  B67_MCASTCOOKIE_NONE		0xFFFF
#define B67_SHM_SH_SSIDLEN(idx)		(0x0368 + (idx))	/* A byte */
#define  B67_SSIDLEN_HIDDEN		0x80
#define B67_SHM_SH_BSSID		0x0456	/* Three halfwords */
/*
 * 32-bit words that the stock driver zeroes as a STA enters PM 1, objects
 * 0xec-0xee and 0x6fb (sta-mode.md 6.2 "Stock session 6d" [M]); what they
 * are is not known
 */
#define B67_SHM_SH_PS_UNK_3B0		0x03B0	/* Three */
#define B67_SHM_SH_PS_UNK_1BEC		0x1BEC

/* Of the BSSes other than the first: the bits of the index are the others' */
static const u8 b67_bss_addr_mask[ETH_ALEN] = {
	0xFF, 0xFF, 0xFF, 0xFF, 0xFF, (u8)~(B67_BSSES - 1)
};

/*
 * The power in the response blocks of the legacy rates at 20 MHz, +0xe of each
 * block (ap.md 3.4): of OFDM 6, 9, 12, 18, 24, 36, 48 and 54 MBit/s, and of
 * CCK 1, 2, 5.5 and 11 MBit/s, in that order
 */
#define B67_SHM_SH_PWR_OFDM6		0x0512
#define  B67_SHM_SH_PWR_OFDM_STEP	0x20
#define B67_SHM_SH_PWR_CCK1		0x0612
#define  B67_SHM_SH_PWR_CCK_STEP	0x22	/* To that of 2 MBit/s, ... */

#define B67_HOSTF1_BSS			0x0004	/* Without it no DTIM_TBTT, no beacon */
/*
 * The beacons' PHY control: the rate's byte, the PLCP code of b67's hw_value,
 * above 0x40 and the format, as in the rate entries' +8 and +9 (ap.md 12.4
 * [I]); 0x0b41 of OFDM 6 MBit/s, 0x0a40 of CCK 1 MBit/s and 0x0044 of HE MCS 0
 * [M]. What bit 6 is, is not known.
 */
#define B67_BEACPHYCTL_RATE		GENMASK(15, 8)
#define B67_BEACPHYCTL_UNK_40		0x0040
#define B67_BEACPHYCTL_FORMAT		GENMASK(2, 0)
/*
 * SHM 0x1c of OFDM and of CCK (ap.md 3.5 [M], at 6 and 1 MBit/s; 12.6 [M], of
 * OFDM 6 MBit/s on 2.4 GHz too); of a beacon at another rate, that of its
 * modulation, which is not known to be its own (BCNRATE.md Q1)
 */
#define B67_BTSFOFF_OFDM		0x003A
#define B67_BTSFOFF_CCK			0x0183

#define B67_MMIO_PRETBTT		0x712	/* Inferred */
#define B67_PRETBTT_US			5000
/*
 * A STA's at its join, in SHM 0x96 and 0x712 (sta-mode.md 6.2 "Station beacon
 * delivery" [M])
 */
#define B67_PRETBTT_STA_US		512
#define B67_MMIO_UNK_78C		0x78C
#define  B67_UNK_78C_STOP		3

/*
 * A template has one buffer only (ap.md 2.1): it is left alone this long
 * before a beacon is due, and after the BEACON_TX_OK of the last beacon of the
 * TBTT for its time on air and this long, as they go out one after the other.
 */
#define B67_TPL_GUARD_BEFORE_US		1000
#define B67_TPL_GUARD_AFTER_US		3000

/* Of the TIM element: its length up to the bitmap control, and a bit there */
#define B67_TIM_LEN			(sizeof(struct element) + \
					 offsetofend(struct ieee80211_tim_ie, \
						     bitmap_ctrl))
#define B67_TIM_CTL_GROUP		BIT(0)

void b67_write_addr(struct b67_wl *wl, u16 offset, const u8 *addr)
{
	unsigned int i;

	for (i = 0; i < ETH_ALEN; i += 2)
		b67_shm_write16(wl, B67_SHM_SHARED, offset + i,
				get_unaligned_le16(&addr[i]));
}

/* The BSSID at AMT[0x3e] and SHM 0x456, or none; with the MAC suspended */
static void b67_bssid_write(struct b67_wl *wl, const u8 *bssid)
{
	static const u8 none[ETH_ALEN];

	b67_amt_write(wl, B67_AMT_BSSID, bssid,
		      bssid ? B67_AMT_F_BSSID : 0);
	b67_write_addr(wl, B67_SHM_SH_BSSID, bssid ?: none);
}

/* The table of the SSIDs, by the BSS index */
void b67_write_ssid(struct b67_wl *wl, u8 idx, const u8 *ssid,
		    unsigned int len)
{
	u16 index = idx * B67_SRCHM_STRIDE;
	u8 buf[IEEE80211_MAX_SSID_LEN] = { };
	unsigned int i;

	if (len)
		memcpy(buf, ssid, len);
	b67_shm_write32(wl, B67_SHM_SRCHM, index, len);
	for (i = 0; i < sizeof(buf); i += sizeof(u32))
		b67_shm_write32(wl, B67_SHM_SRCHM,
				index + 1 + i / sizeof(u32),
				get_unaligned_le32(&buf[i]));
}

/* The BSS color change announcement: its length and the bits of its color */
#define B67_BCCA_LEN			5
#define B67_BCCA_COLOR			GENMASK(5, 0)

/*
 * The beacon after a color change, at its first whole write, in the frame of
 * LEN bytes at F: the BSS color change announcement with count 0 and the new
 * color, after the HE Operation, where hostapd has it in the countdown
 * (ieee802_11_build_ap_params()). The stock driver's first beacon with the new
 * color has it, the next none (ap.md 2.10, Q43); mac80211's beacon after has
 * none: it is the next write once the beacon with it is sent
 * (b67_color_due()). Not before mac80211 has given that beacon
 * (b67_color_given()); none for a change whose end failed, which keeps the old
 * color (cfg.c ieee80211_color_change_finalize()). Again at a write while it
 * is in: hostapd's beacon after, at each BSS's end (drv_callbacks.c
 * hostapd_event_color_change()), can come after the write, and the pre-TBTT
 * interrupt writes again. That write is for the TBTT of count 0 too, as
 * b67_color_due() makes it out at a pass whose template goes with a TBTT
 * after. None in a protected beacon (b67_bcnprot()), whose MIC covers the
 * elements as mac80211 gave them: as mac80211's other drivers', none after a
 * change. Returns the bytes added.
 */
static unsigned int b67_color_end(const struct ieee80211_vif *vif,
				  struct b67_beacon *b, u8 *f,
				  unsigned int len)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	const struct ieee80211_bss_conf *conf = &vif->bss_conf;
	const struct element *op;
	unsigned int at, i;

	if (b->color_end == B67_COLOR_END_OUT)
		b->color_end = B67_COLOR_END_NONE;
	if (b->color_end != B67_COLOR_END_GIVEN &&
	    b->color_end != B67_COLOR_END_IN)
		return 0;
	b->color_end = B67_COLOR_END_NONE;
	if (b->prot || !conf->he_bss_color.enabled ||
	    conf->he_bss_color.color != b->color ||
	    cfg80211_find_ext_elem(WLAN_EID_EXT_BSS_COLOR_CHG_ANN, f + ies,
				   len - ies))
		return 0;
	op = cfg80211_find_ext_elem(WLAN_EID_EXT_HE_OPERATION, f + ies,
				    len - ies);
	if (!op || len + B67_BCCA_LEN > B67_TPL_SIZE - B67_TPL_HDR)
		return 0;
	at = op->data + op->datalen - f;
	memmove(f + at + B67_BCCA_LEN, f + at, len - at);
	f[at] = WLAN_EID_EXTENSION;
	f[at + 1] = B67_BCCA_LEN - 2;
	f[at + 2] = WLAN_EID_EXT_BSS_COLOR_CHG_ANN;
	f[at + 3] = 0;
	f[at + 4] = b->color & B67_BCCA_COLOR;
	for (i = 0; i < ARRAY_SIZE(b->cntdwn); i++)
		if (b->cntdwn[i] >= at)
			b->cntdwn[i] += B67_BCCA_LEN;
	b->color_end = B67_COLOR_END_IN;
	return B67_BCCA_LEN;
}

/*
 * The beacons' rate: that of hostapd's beacon_rate (ax_bcnrate,
 * b67_beacon_rate_of()), else the lowest basic rate (b67_basic_low()), as
 * stock's: OFDM 6 MBit/s under the basic rates 6, 12 and 24 on 2.4 GHz (ap.md
 * 12.6 [M]), and the band's lowest under its default ones, CCK 1 MBit/s on 2.4
 * GHz and OFDM 6 on 5 GHz (2.2 [M]). mac80211's, ath11k's, mt76's and
 * iwlwifi's is the lowest basic rate too. One for all BSSes, the first's
 * (b67_mbss_refusal()).
 */
static const struct ieee80211_rate *b67_beacon_rate(const struct b67_wl *wl)
{
	return wl->ap.bcn_rate ?: b67_basic_low(wl);
}

static bool b67_rate_cck(const struct ieee80211_rate *rate)
{
	return FIELD_GET(B67_RATE_FORMAT, rate->hw_value) == B67_FORMAT_CCK;
}

/* The PLCP of the image's frame, in the template's header */
static void b67_beacon_plcp(struct b67_wl *wl, struct b67_beacon *b)
{
	put_unaligned_le32(b67_plcp_legacy(b->len + FCS_LEN,
					   b67_beacon_rate(wl)->hw_value),
			   b->tpl);
}

/*
 * The group frames of the nontransmitted BSSes of B's multiple BSSID set
 * (ax_mbssid) in the TIM of B's image: in the traffic indication virtual
 * bitmap, bit k for the BSS of BSSID index k, whose group frames go after
 * this DTIM beacon (802.11 TIM element with a Multiple BSSID set). Their bits
 * are 1 to 2^n - 1, which no station has: hostapd's AIDs of a set start at
 * 2^n (ieee802_11.c), and mac80211 leaves them clear, as it knows nothing of
 * frames that the driver holds (no HOST_BROADCAST_PS_BUFFERING, which only
 * ax_bcnprot sets, and that refuses them). That of the BSS itself is bit 0 of
 * the bitmap control, the microcode's from SHM 0x322 (ap.md 2.3, 2.6 [I]).
 * The TIM is encoded again as mac80211 does
 * (ieee80211_beacon_add_tim_pvb()): from the octet N1, the largest even one
 * with none set before it, to the last with one set; with a bit of octet 0
 * or 1, N1 is 0. What follows it moves, and the counts' offsets with it.
 * Returns false if the frame would not fit the template.
 */
static bool b67_tim_nontx(struct b67_wl *wl, struct b67_beacon *b)
{
	u8 *tim = b->tpl + B67_TPL_HDR + b->tim;
	u8 vb[IEEE80211_MAX_TIM_LEN] = { };
	unsigned int old_len = sizeof(struct element) + tim[1], len, n1, n2;
	unsigned int i, pvb = 0;
	int delta;

	b->nontx_in = 0;
	if (!b->nontx)
		return true;
	BUILD_BUG_ON(sizeof(b->nontx) > 2);
	if (b->tim + old_len > b->len)
		return false;
	n1 = tim[sizeof(struct element) + 2] & ~B67_TIM_CTL_GROUP;
	if (tim[1] > B67_TIM_LEN - sizeof(struct element))
		pvb = tim[1] - (B67_TIM_LEN - sizeof(struct element));
	if (n1 + pvb > sizeof(vb))
		return false;
	memcpy(vb + n1, tim + B67_TIM_LEN, pvb);
	vb[0] |= b->nontx & 0xFF;
	vb[1] |= b->nontx >> 8;
	for (n2 = sizeof(vb) - 1; n2 && !vb[n2]; n2--)
		;
	len = B67_TIM_LEN + n2 + 1;
	delta = (int)len - (int)old_len;
	if (b->len + delta > B67_TPL_SIZE - B67_TPL_HDR)
		return false;
	memmove(tim + len, tim + old_len, b->len - (b->tim + old_len));
	tim[1] = len - sizeof(struct element);
	tim[sizeof(struct element) + 2] &= B67_TIM_CTL_GROUP;
	memcpy(tim + B67_TIM_LEN, vb, n2 + 1);
	b->len += delta;
	for (i = 0; i < ARRAY_SIZE(b->cntdwn); i++)
		if (b->cntdwn[i] > b->tim)
			b->cntdwn[i] += delta;
	b67_beacon_plcp(wl, b);
	b->nontx_in = b->nontx;
	return true;
}

/*
 * The bytes of the Management MIC element that the elements IES of LEN end
 * with, or 0: mac80211 puts it after all others in a beacon it protects
 * (ieee80211_beacon_protect()), of 16 bytes with BIP-CMAC-128, else of 24.
 * Its MIC covers the frame as given (802.11-2020 12.5.4), but for the
 * duration, the sequence control and the timestamp, which the hardware fills
 * (mac/ap.md 2.1 [M]). Of a BIGTK, which nl80211 takes with ax_bcnprot only
 * (b67_ap_bigtk()).
 */
static u8 b67_beacon_mme(const u8 *ies, unsigned int len)
{
	const struct element *elem, *last = NULL;

	for_each_element(elem, ies, len)
		last = elem;
	if (last && for_each_element_completed(elem, ies, len) &&
	    last->id == WLAN_EID_MMIE &&
	    (last->datalen == sizeof(struct ieee80211_mmie) - 2 ||
	     last->datalen == sizeof(struct ieee80211_mmie_16) - 2))
		return sizeof(*last) + last->datalen;
	return 0;
}

static u32 b67_beacon_int_us(const struct b67_ap *ap)
{
	return ap->beacon_int * 1024;
}

/*
 * The DTIM count of TBTT number TBTT with a DTIM period of PERIOD: 0 where the
 * TSF is a multiple of PERIOD intervals, one more for each TBTT before it, as
 * mac80211 counts from the TSF (util.c ieee80211_recalc_dtim()). That of the
 * microcode on air with period 2: 0 at even TBTT numbers, 1 at odd, in 306 of
 * 306 beacons (BCNPROT.md R6b [M]).
 */
static u8 b67_dtim_count(u64 tbtt, u8 period)
{
	u32 rem = 0;

	if (period)
		div_u64_rem(tbtt, period, &rem);
	return rem ? period - rem : 0;
}

/* The DTIM count of a beacon FRAME whose TIM element is at TIM */
static u8 *b67_tim_count(u8 *frame, unsigned int tim)
{
	return frame + tim + sizeof(struct element) +
	       offsetof(struct ieee80211_tim_ie, dtim_count);
}

/*
 * EMA (ax_ema): whether mac80211's beacons of VIF are a set whose profiles
 * take turns, hostapd's mbssid=2 (mac80211's ema_ap, of nl80211's EMA flag,
 * which it takes with ema_max_profile_periodicity only)
 */
static bool b67_ema(const struct ieee80211_vif *vif)
{
	return b67_modparam_ax_ema && vif->bss_conf.ema_ap;
}

/* Whether the profiles of an EMA image's set take turns: more than one beacon */
static bool b67_ema_turns(const struct b67_beacon *b)
{
	return b->ema_period > 1;
}

/*
 * mac80211's template of VIF: with TURN 0 or more (EMA) its beacon of that
 * turn of the set, with the Multiple BSSID element of that index and the
 * Reduced Neighbor Report elements of the BSSes not in it, NULL past the
 * last (ieee80211_beacon_get_template_ema_index()); else the beacon with
 * all the set's profiles
 */
static struct sk_buff *b67_beacon_tpl(struct b67_wl *wl,
				      struct ieee80211_vif *vif,
				      struct ieee80211_mutable_offsets *offs,
				      int turn)
{
	if (turn < 0)
		return ieee80211_beacon_get_template(wl->hw, vif, offs, 0);
	return ieee80211_beacon_get_template_ema_index(wl->hw, vif, offs, 0,
						       turn);
}

/*
 * The profile periodicity of the Multiple BSSID Configuration element in the
 * elements IES of LEN, of hostapd's EMA (hostapd_eid_mbssid_config()): in how
 * many beacons all the set's profiles are, its number of Multiple BSSID
 * elements, which mac80211 gives one in each beacon of the set; 1 without
 */
static u8 b67_ema_period(const u8 *ies, unsigned int len)
{
	const struct ieee80211_multiple_bssid_configuration *c;
	const struct element *elem;

	elem = cfg80211_find_ext_elem(WLAN_EID_EXT_MULTIPLE_BSSID_CONFIGURATION,
				      ies, len);
	if (!elem || elem->datalen < 1 + sizeof(*c))
		return 1;
	c = (const void *)(elem->data + 1);
	return c->profile_periodicity ?: 1;
}

/* The Nontransmitted BSSID Profile subelement of the Multiple BSSID element */
#define B67_MBSSID_PROFILE		0

/*
 * The capability of the profile of BSSID index INDEX in the Multiple BSSID
 * elements of the elements IES of LEN: its Nontransmitted BSSID Capability
 * element, the first in it, as hostapd builds it (hostapd_eid_mbssid()) and
 * ath12k reads it (ath12k_mac_set_arvif_ies()). False if no profile has that
 * index.
 */
static bool b67_profile(const u8 *ies, unsigned int len, u8 index,
			u16 *capab)
{
	const struct element *elem, *sub, *idx;

	for_each_element_id(elem, WLAN_EID_MULTIPLE_BSSID, ies, len) {
		if (elem->datalen < 1)
			continue;
		for_each_element(sub, elem->data + 1, elem->datalen - 1) {
			if (sub->id != B67_MBSSID_PROFILE || sub->datalen < 4 ||
			    sub->data[0] != WLAN_EID_NON_TX_BSSID_CAP ||
			    sub->data[1] != sizeof(*capab))
				continue;
			idx = cfg80211_find_elem(WLAN_EID_MULTI_BSSID_IDX,
						 sub->data, sub->datalen);
			if (!idx || idx->datalen < 1 || idx->data[0] != index)
				continue;
			*capab = get_unaligned_le16(sub->data + 2);
			return true;
		}
	}
	return false;
}

/*
 * The BSSID indexes of the profiles in the Multiple BSSID elements of the
 * elements IES of LEN, as bits (those of struct b67_beacon's nontx)
 */
static u16 b67_profiles(const u8 *ies, unsigned int len)
{
	u16 capab, bits = 0;
	unsigned int i;

	for (i = 1; i < BITS_PER_TYPE(bits); i++)
		if (b67_profile(ies, len, i, &capab))
			bits |= BIT(i);
	return bits;
}

/*
 * mac80211's beacon of an interface: with a DTIM period above 1, one it
 * protects (b67_beacon_mme()), or with ALL any, with the DTIM count COUNT,
 * that of its TBTT (b67_dtim_count()). Its MIC covers the count (802.11-2020
 * 12.5.4), which the microcode writes on air for each TBTT (BCNPROT.md R6b
 * [M]). mac80211 keeps its count in a template
 * (ieee80211_beacon_get_template()) and counts it down by one, from 0 to the
 * period less 1, in each beacon of ieee80211_beacon_get_tim(), the one for
 * each TBTT of drivers without templates: so after the template, that, up to
 * the period times, until its count is COUNT. Not in a countdown, which
 * ieee80211_beacon_get_tim() counts too: the template's count stays then
 * (b67_beacon_dtim()). With EMA (TURN 0 or more, b67_beacon_ema()) the beacon
 * of that turn of the set, taken again after the count's: one of
 * ieee80211_beacon_get_tim() has all the set's profiles.
 */
static struct sk_buff *b67_beacon_take(struct b67_wl *wl,
				       struct ieee80211_vif *vif,
				       struct ieee80211_mutable_offsets *offs,
				       u8 count, bool all, int turn)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	u8 period = vif->bss_conf.dtim_period;
	struct sk_buff *skb;
	bool counted = false;
	u16 tim, tim_len;
	unsigned int k;

	skb = b67_beacon_tpl(wl, vif, offs, turn);
	if (!skb || offs->cntdwn_counter_offs[0] ||
	    skb->len < offs->tim_offset + B67_TIM_LEN ||
	    offs->tim_offset < ies ||
	    (!all && !b67_beacon_mme(skb->data + ies, skb->len - ies)))
		return skb;
	for (k = 0; k < period; k++) {
		if (*b67_tim_count(skb->data, offs->tim_offset) == count)
			break;
		dev_kfree_skb_any(skb);
		skb = ieee80211_beacon_get_tim(wl->hw, vif, &tim, &tim_len, 0);
		counted = true;
		memset(offs, 0, sizeof(*offs));
		if (!skb || skb->len < tim + B67_TIM_LEN)
			break;
		offs->tim_offset = tim;
		offs->tim_length = tim_len;
	}
	if (skb && counted && turn >= 0) {
		dev_kfree_skb_any(skb);
		skb = b67_beacon_tpl(wl, vif, offs, turn);
	}
	return skb;
}

/*
 * As b67_beacon_take(), of the beacon of TURN of an EMA set, or of turn 0
 * where mac80211 has fewer beacons, which *TURN is then
 */
static struct sk_buff *b67_beacon_turn(struct b67_wl *wl,
				       struct ieee80211_vif *vif,
				       struct ieee80211_mutable_offsets *offs,
				       u8 count, u32 *turn)
{
	struct sk_buff *skb;

	skb = b67_beacon_take(wl, vif, offs, count, false, *turn);
	if (skb || !*turn)
		return skb;
	*turn = 0;
	return b67_beacon_take(wl, vif, offs, count, false, 0);
}

/*
 * EMA (b67_ema()): as b67_beacon_take(), mac80211's beacon of the set for TBTT
 * number TBTT, that of turn TBTT modulo the profile periodicity of the last
 * image (b67_ema_period()). So the turns go as the TSF counts the TBTTs: an
 * image fetched for a TBTT goes out at that TBTT [I: BCNPROT.md Router
 * result 5b, every protected image with the DTIM count of its TBTT in its
 * MIC, 1825 of 1825 beacons]; one put off leaves the turn before on air at
 * its TBTT, a profile there twice and another not at all for a period, and
 * the next is in turn again. Taken again for the turn of another
 * periodicity, as at the first image or where hostapd's set changes.
 */
static struct sk_buff *b67_beacon_ema(struct b67_wl *wl,
				      struct ieee80211_vif *vif,
				      struct ieee80211_mutable_offsets *offs,
				      struct b67_beacon *b, u64 tbtt, u8 count,
				      u32 *turn)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	struct sk_buff *skb;
	u8 period;
	u32 now;

	*turn = 0;
	if (b->ema_period)
		div_u64_rem(tbtt, b->ema_period, turn);
	skb = b67_beacon_turn(wl, vif, offs, count, turn);
	if (!skb)
		return NULL;
	period = skb->len > ies ?
		 b67_ema_period(skb->data + ies, skb->len - ies) : 1;
	if (period != b->ema_period) {
		b->ema_period = period;
		div_u64_rem(tbtt, period, &now);
		if (now != *turn) {
			dev_kfree_skb_any(skb);
			*turn = now;
			skb = b67_beacon_turn(wl, vif, offs, count, turn);
		}
	}
	return skb;
}

/*
 * With HOST_BROADCAST_PS_BUFFERING (ax_bcnprot) mac80211 holds the group
 * frames of an interface for after its DTIM beacon, and the group bit of the
 * TIM of its beacon with the DTIM count 0 says whether it has some (tx.c
 * __ieee80211_beacon_add_tim()); it gives them once such a beacon is taken
 * (b67_tx_buffered_bc()). Without, they come for queue 0x24
 * (IEEE80211_TX_CTL_SEND_AFTER_DTIM) as they arrive. Either way they go
 * after a DTIM beacon whose bit of SHM 0x322 is set, which the microcode puts
 * in it (ap.md 2.3, 2.6, 13.2 [M on air]); in a protected one, whose MIC
 * covers it, it is mac80211's (b67_bss_decide()).
 */
static bool b67_ps_buffering(const struct b67_wl *wl)
{
	return ieee80211_hw_check(wl->hw, HOST_BROADCAST_PS_BUFFERING);
}

/* The bitmap control of a beacon FRAME whose TIM element is at TIM */
static u8 *b67_tim_ctl(u8 *frame, unsigned int tim)
{
	return frame + tim + sizeof(struct element) +
	       offsetof(struct ieee80211_tim_ie, bitmap_ctrl);
}

/*
 * Whether B is a protected image of a DTIM beacon: one with the MME, whose
 * DTIM count, that of its TBTT (b67_beacon_dtim()), is 0. Its group bit is
 * mac80211's.
 */
static bool b67_beacon_pdtim(struct b67_beacon *b)
{
	return b->mme && !*b67_tim_count(b->tpl + B67_TPL_HDR, b->tim);
}

/* Whether B is a protected image of the DTIM of TBTT number TBTT */
static bool b67_beacon_dtim_of(struct b67_beacon *b, u64 tbtt)
{
	return b->tbtt == tbtt && b67_beacon_pdtim(b);
}

/*
 * Whether B, a protected image of the DTIM of TBTT TO, stays in the hardware
 * to that TBTT: once its decision is taken (b67_bss_decide()), or with its
 * group bit, whose frames went on 0x24 as it was taken; both only with
 * HOST_BROADCAST_PS_BUFFERING. An image taken again for the TBTT, as a
 * station wakes or dozes, has mac80211's bit of then in its MIC, while 0x322
 * and 0x24 keep the first's: a 0x322 written 3 ms before the TBTT did not
 * undo one written at the fetch, and the microcode set the bit (BCNPROT.md
 * Router result 4 [I]). So the fetch waits for the next TBTT: the cost is
 * one beacon with the TIM of the fetch, where a station that dozed since
 * finds its bit only in the next beacon it listens to.
 */
static bool b67_beacon_kept(struct b67_beacon *b, u64 to)
{
	return b67_beacon_dtim_of(b, to) &&
	       (b->group_in ||
		*b67_tim_ctl(b->tpl + B67_TPL_HDR, b->tim) & B67_TIM_CTL_GROUP);
}

/*
 * Of a protected image for TBTT number TBTT: without its MME where its DTIM
 * count is not that of TBTT, as in a countdown (b67_beacon_take()), so that
 * no MIC goes out for another count than the one on air. Protected receivers
 * drop it, as they drop one whose MIC fails (mac80211's rx.c
 * ieee80211_drop_unencrypted_mgmt()). Its count and group bit are then those
 * of an image without (b67_beacon_get()). True if so.
 */
static bool b67_beacon_dtim(struct b67_wl *wl, struct ieee80211_vif *vif,
			    struct b67_beacon *b, u64 tbtt)
{
	struct ieee80211_tim_ie *tim;
	u8 *frame = b->tpl + B67_TPL_HDR;

	if (!b->mme)
		return false;
	if (*b67_tim_count(frame, b->tim) ==
	    b67_dtim_count(tbtt, vif->bss_conf.dtim_period))
		return false;
	b->len -= b->mme;
	memset(frame + b->len, 0, b->mme);
	b->mme = 0;
	b->bare++;
	tim = (void *)(frame + b->tim + sizeof(struct element));
	tim->dtim_count = 0;
	tim->bitmap_ctrl &= ~B67_TIM_CTL_GROUP;
	b67_beacon_plcp(wl, b);
	return true;
}

static u16 b67_nontx_held(struct b67_wl *wl, const struct b67_bss *tx);

/*
 * The beacon that mac80211 has for an interface, as the image of the template
 * for TBTT number TBTT, 0 for the next (b67_beacon_take()). With a TIM
 * position other than 0 only one whose TIM is there, less the SSID's length,
 * is taken: the microcode has one word of it for all BSSes.
 */
static int b67_beacon_get(struct b67_wl *wl, struct ieee80211_vif *vif,
			  struct b67_beacon *b, u16 timbpos, u64 tbtt)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	struct ieee80211_mutable_offsets offs = { };
	struct ieee80211_tim_ie *tim;
	struct ieee80211_mgmt *mgmt;
	const struct element *ssid;
	struct sk_buff *skb;
	int err = -EINVAL;
	unsigned int i;
	u8 ssid_len, count;
	u32 turn = 0;
	u64 tsf;

	if (!tbtt) {
		b67_tsf_read(wl, &tsf);
		tbtt = div_u64(tsf, b67_beacon_int_us(&wl->ap)) + 1;
	}
	count = b67_dtim_count(tbtt, vif->bss_conf.dtim_period);
	if (b67_ema(vif))
		skb = b67_beacon_ema(wl, vif, &offs, b, tbtt, count, &turn);
	else
		skb = b67_beacon_take(wl, vif, &offs, count, false, -1);
	if (!skb)
		return -ENOENT;
	if (skb->len > B67_TPL_SIZE - B67_TPL_HDR ||
	    skb->len < offs.tim_offset + B67_TIM_LEN ||
	    offs.tim_offset < ies) {
		dev_err_ratelimited(&wl->core->dev, "beacon of %u bytes, TIM at %u: no template for it\n",
				    skb->len, offs.tim_offset);
		goto out;
	}
	ssid = cfg80211_find_elem(WLAN_EID_SSID, skb->data + ies,
				  skb->len - ies);
	ssid_len = ssid ? ssid->datalen : 0;
	if (timbpos && B67_TPL_HDR + offs.tim_offset - ssid_len != timbpos) {
		dev_err_ratelimited(&wl->core->dev, "beacon with the TIM at %u and an SSID of %u bytes: not where the first BSS has the TIM\n",
				    offs.tim_offset, ssid_len);
		goto out;
	}

	memset(b->tpl, 0, sizeof(b->tpl));
	mgmt = (struct ieee80211_mgmt *)(b->tpl + B67_TPL_HDR);
	memcpy(mgmt, skb->data, skb->len);
	mgmt->duration = 0;
	mgmt->seq_ctrl = 0;
	mgmt->u.beacon.timestamp = 0;
	b->ssid_len = ssid_len;
	b->mme = b67_beacon_mme(skb->data + ies, skb->len - ies);
	b->prot = b->mme;
	b->group_in = false;
	/* The TIM of a protected beacon stays mac80211's: in the MIC */
	if (b->prot) {
		b->bigtk = false;
	} else {
		tim = (void *)((u8 *)mgmt + offs.tim_offset +
			       sizeof(struct element));
		tim->dtim_count = 0;
		tim->bitmap_ctrl &= ~B67_TIM_CTL_GROUP;
	}
	/* That of a protected beacon stays mac80211's */
	b->tpc = !b->prot &&
		 b67_tpc_elem(wl, (u8 *)mgmt + ies, skb->len - ies);
	/* mac80211 does not tell of it when the beacon changes */
	b->hidden = !ssid || !memchr_inv(ssid->data, 0, ssid->datalen);
	b->privacy = le16_to_cpu(mgmt->u.beacon.capab_info) &
		     WLAN_CAPABILITY_PRIVACY;
	b->tim = offs.tim_offset;
	for (i = 0; i < ARRAY_SIZE(b->cntdwn); i++)
		b->cntdwn[i] = offs.cntdwn_counter_offs[i] < skb->len ?
			       offs.cntdwn_counter_offs[i] : 0;
	b->len = skb->len + b67_color_end(vif, b, (u8 *)mgmt, skb->len);
	b67_beacon_plcp(wl, b);
	b67_beacon_dtim(wl, vif, b, tbtt);
	/* Its group bit is mac80211's: the frames it stands for go now */
	if (b67_ps_buffering(wl) && b67_beacon_pdtim(b))
		b->drained += b67_tx_buffered_bc(wl, vif);
	if (b67_ema(vif)) {
		b->ema_turn = turn;
		b->profiles = b67_profiles(skb->data + ies, skb->len - ies);
	}
	/*
	 * Where the profiles take turns, each TBTT is the DTIM of the
	 * nontransmitted BSSes whose profiles its beacon has, with their DTIM
	 * period the periodicity (b67_ema_refusal()): the bits of those whose
	 * group frames the host holds, at each image
	 */
	if (b67_ema(vif) && b67_ema_turns(b))
		b->nontx = b67_nontx_held(wl, (void *)vif->drv_priv) &
			   b->profiles;
	if (!b67_tim_nontx(wl, b))
		dev_err_ratelimited(&wl->core->dev, "beacon of %u bytes: no room for the group bits %04x of its nontransmitted BSSes in its TIM\n",
				    b->len, b->nontx);
	err = 0;
out:
	dev_kfree_skb_any(skb);
	return err;
}

/*
 * The words of @buf from template RAM offset @offset, a multiple of 4, as the
 * stock driver writes them (mac/tx.md 7.1): the RAM advances its address by a
 * word at every data write, so RAM_CONTROL is written once, then the words.
 * They are little-endian: the MAC is never big-endian, as neither b67 nor the
 * stock driver sets B67_MACCTL_BE. @len is at least 4.
 */
void b67_tpl_write(struct b67_wl *wl, u16 offset, const u8 *buf,
		   unsigned int len)
{
	unsigned int i;

	b67_write32(wl, B67_MMIO_RAM_CONTROL, offset);
	for (i = 0; i < len; i += sizeof(u32))
		b67_write32(wl, B67_MMIO_RAM_DATA, get_unaligned_le32(&buf[i]));
}

void b67_ssid_len(struct b67_wl *wl, u8 idx, u8 mask, u8 set)
{
	u16 offset = B67_SHM_SH_SSIDLEN(idx);
	unsigned int shift = offset & 1 ? 8 : 0;
	u16 val;

	val = b67_shm_read16(wl, B67_SHM_SHARED, offset & ~1);
	val = (val & ~((u8)~mask << shift)) | set << shift;
	b67_shm_write16(wl, B67_SHM_SHARED, offset & ~1, val);
}

/*
 * The key word of the group frames of a BSS at its start: with privacy and
 * the hardware's crypto, that of CCMP before the key
 */
static u16 b67_beacon_key(const struct b67_beacon *b)
{
	return b->privacy && b67_modparam_ax_hwcrypt ? B67_KEYW_NO_GROUP : 0;
}

/* Where the TIM is, less the SSID's length, which the microcode adds */
static u16 b67_timbpos(const struct b67_beacon *b)
{
	return B67_TPL_HDR + b->tim - b->ssid_len;
}

/*
 * The other BSS of @ap of the first index from *@n on that is on, which *@n
 * is then; NULL after the last. For a walk of them in the order of their
 * indexes: for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++).
 */
static struct b67_bss *b67_bss_next_on(const struct b67_ap *ap,
				       unsigned int *n)
{
	for (; *n < B67_MBSS; (*n)++)
		if (ap->mbss[*n] && ap->mbss[*n]->on)
			return ap->mbss[*n];
	return NULL;
}

/*
 * As b67_bss_next_on(), of those with beacons of their own: not of a
 * nontransmitted BSS, whose profile is in another's (b67_nontx_start())
 */
static struct b67_bss *b67_bss_next_beacons(const struct b67_ap *ap,
					    unsigned int *n)
{
	struct b67_bss *bss;

	for (; (bss = b67_bss_next_on(ap, n)); (*n)++)
		if (!bss->tx)
			return bss;
	return NULL;
}

/* Whether a nontransmitted BSS is on */
static bool b67_nontx_on(const struct b67_ap *ap)
{
	const struct b67_bss *bss;
	unsigned int n;

	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++)
		if (bss->tx)
			return true;
	return false;
}

/*
 * The bits, by BSSID index, of the nontransmitted BSSes of TX whose group
 * frames the host holds (b67_bss_hold())
 */
static u16 b67_nontx_held(struct b67_wl *wl, const struct b67_bss *tx)
{
	struct b67_bss *bss;
	unsigned int n;
	u16 held = 0;

	for (n = 0; (bss = b67_bss_next_on(&wl->ap, &n)); n++)
		if (bss->tx == tx && b67_tx_group_held(wl->tx, bss->idx))
			held |= BIT(bss->bssid_index);
	return held;
}

/* That of the templates in use but one, which all have it; 0 if none is */
static u16 b67_timbpos_others(const struct b67_ap *ap,
			      const struct b67_beacon *b)
{
	const struct b67_bss *bss = ap->first;
	unsigned int n;

	if (&bss->beacon != b && bss->beacon.written)
		return b67_timbpos(&bss->beacon);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.written && &bss->beacon != b)
			return b67_timbpos(&bss->beacon);
	return 0;
}

/*
 * The template of the BSS with that index. The microcode stops at a template
 * with an SSID of no bytes that is not marked as hidden.
 */
static void b67_beacon_write(struct b67_wl *wl, u8 idx,
			     const struct b67_beacon *b)
{
	u8 hidden = b->hidden ? B67_SSIDLEN_HIDDEN : 0;

	if (hidden)
		b67_ssid_len(wl, idx, 0xFF, hidden);
	b67_tpl_write(wl, B67_TPL(idx), b->tpl, B67_TPL_HDR);
	b67_tpl_write(wl, B67_TPL(idx) + B67_TPL_HDR, b->tpl + B67_TPL_HDR,
		      b->len);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TPL_LEN(idx),
			B67_TPL_HDR + b->len);
	b67_ssid_len(wl, idx, 0, b->ssid_len | hidden);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TIMBPOS,
			b67_timbpos(b));
}

/* The signal extension of OFDM on 2.4 GHz (802.11 ERP-OFDM), in us */
#define B67_SIGNAL_EXT_US		6

/*
 * Of a frame of that length without FCS, at the beacons' rate, as 802.11's
 * TXTIME of HR/DSSS, OFDM and ERP-OFDM: of CCK with the long preamble, 192 us
 * and the data; of OFDM, the preamble and the SIGNAL, 20 us, and the symbols
 * of the SERVICE, the data and the tail, of 4 us each, of 4 bits for each
 * MBit/s; on 2.4 GHz, the signal extension after them. Stock's at 1 and 6
 * MBit/s (ap.md 2.2 [M]), and at OFDM 6 MBit/s on 2.4 GHz with the extension
 * (12.6 [M]: 582 us of 412 bytes); at other rates it is not known whether the
 * microcode wants the same (BCNRATE.md Q2).
 */
static u16 b67_beacon_us(struct b67_wl *wl, u16 len)
{
	const struct ieee80211_rate *rate = b67_beacon_rate(wl);
	u16 us;

	if (b67_rate_cck(rate))
		return 192 + DIV_ROUND_UP(80 * len, rate->bitrate);
	us = 20 + 4 * DIV_ROUND_UP(16 + 6 + 8 * len, rate->bitrate * 2 / 5);
	return b67_band_2g(wl) ? us + B67_SIGNAL_EXT_US : us;
}

/* The SHM word of the power of the rate's response block (ap.md 3.4) */
static u16 b67_beacon_pwr(const struct b67_wl *wl,
			  const struct ieee80211_rate *rate)
{
	const struct ieee80211_rate *r;
	bool cck = b67_rate_cck(rate);
	unsigned int k = 0;

	/* Its place among those of its modulation, which go up in the band */
	for (r = wl->sband.bitrates; r < rate; r++)
		k += b67_rate_cck(r) == cck;
	if (cck)
		return B67_SHM_SH_PWR_CCK1 + k * B67_SHM_SH_PWR_CCK_STEP;
	return B67_SHM_SH_PWR_OFDM6 + k * B67_SHM_SH_PWR_OFDM_STEP;
}

static u16 b67_beacon_btsfoff(const struct b67_wl *wl)
{
	return b67_rate_cck(b67_beacon_rate(wl)) ? B67_BTSFOFF_CCK :
						   B67_BTSFOFF_OFDM;
}

/*
 * The rate of the beacons that mac80211 gives at a BSS's start: hostapd's
 * beacon_rate, which cfg80211 lets through only with
 * NL80211_EXT_FEATURE_BEACON_RATE_LEGACY (ax_bcnrate), as one legacy rate of
 * the band, and no HT, VHT or HE rate, whose features b67 does not have
 * (validate_beacon_tx_rate()). As mt76's and iwlwifi's, the one bit's index
 * in the band's rates. NULL for none; ERR_PTR(-EINVAL) for what is not one
 * legacy rate.
 */
static const struct ieee80211_rate *
b67_beacon_rate_of(const struct b67_wl *wl,
		   const struct ieee80211_bss_conf *conf)
{
	const typeof(conf->beacon_tx_rate.control[0]) *c =
		&conf->beacon_tx_rate.control[wl->sband.band];

	if (memchr_inv(c->ht_mcs, 0, sizeof(c->ht_mcs)) ||
	    memchr_inv(c->vht_mcs, 0, sizeof(c->vht_mcs)) ||
	    memchr_inv(c->he_mcs, 0, sizeof(c->he_mcs)) ||
	    hweight32(c->legacy) > 1 ||
	    c->legacy >= BIT(wl->sband.n_bitrates))
		return ERR_PTR(-EINVAL);
	if (!c->legacy)
		return NULL;
	return &wl->sband.bitrates[__ffs(c->legacy)];
}

/*
 * The beacons' PHY control, power and air time. SHM 0x190 has the power of
 * the response block of their rate in both bytes (ap.md 2.2 [M] at 1 and 6
 * MBit/s, 12.4 [M] at HE MCS 0 with the OFDM blocks').
 */
static void b67_beacon_phy(struct b67_wl *wl)
{
	const struct ieee80211_rate *rate = b67_beacon_rate(wl);
	/* As a rate entry's: which 20 MHz of the channel (inferred) */
	u16 subband = FIELD_GET(B67_CHANSPEC_SB, wl->chanspec) << 2;
	u16 phyctl, pwr;

	phyctl = FIELD_PREP(B67_BEACPHYCTL_RATE,
			    FIELD_GET(B67_RATE_CODE, rate->hw_value)) |
		 B67_BEACPHYCTL_UNK_40 |
		 FIELD_PREP(B67_BEACPHYCTL_FORMAT,
			    FIELD_GET(B67_RATE_FORMAT, rate->hw_value));
	b67_beacon_phyctl(wl, phyctl, subband);
	pwr = b67_shm_read16(wl, B67_SHM_SHARED,
			     b67_beacon_pwr(wl, rate)) & 0xFF;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPWR,
			pwr << 8 | pwr);
	/* The last-started BSS's, at a move too */
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACUS,
			wl->ap.beacus);
}

/*
 * A response has the modulation of the frame it is to. If no basic rate of
 * 2.4 GHz has it, all of CCK count, which are mandatory, or 6 and 24 MBit/s of
 * OFDM, as in the stock driver's map.
 */
static void b67_basic_rates(struct b67_wl *wl, u32 basic_rates)
{
	struct ieee80211_supported_band part = {
		.bitrates = wl->sband.bitrates,
		.n_bitrates = B67_RATES_CCK,
	};
	u32 cck, ofdm;

	wl->ap.basic_rates = basic_rates;
	if (!basic_rates)
		basic_rates = ieee80211_mandatory_rates(&wl->sband);
	if (!b67_band_2g(wl)) {
		b67_update_basic_rates(wl, &wl->sband, basic_rates);
		return;
	}
	cck = basic_rates & GENMASK(B67_RATES_CCK - 1, 0);
	ofdm = basic_rates >> B67_RATES_CCK;
	b67_update_basic_rates(wl, &part,
			       cck ?: GENMASK(B67_RATES_CCK - 1, 0));
	part.bitrates += B67_RATES_CCK;
	part.n_bitrates = wl->sband.n_bitrates - B67_RATES_CCK;
	b67_update_basic_rates(wl, &part, ofdm ?: BIT(0) | BIT(4));
}

/* In the log: the beacons' rate, of one but the band's lowest without hostapd's */
static void b67_beacon_rate_said(struct b67_wl *wl, const struct b67_bss *bss)
{
	const struct ieee80211_rate *rate = b67_beacon_rate(wl);

	if (wl->ap.bcn_rate || rate != wl->sband.bitrates)
		dev_info(&wl->core->dev, "BSS %u: beacons at %u.%u MBit/s%s\n",
			 bss->idx, rate->bitrate / 10, rate->bitrate % 10,
			 wl->ap.bcn_rate ? "" : ", the lowest basic rate");
}

/* With the MAC suspended: a BSS's template's PLCP header for the beacons' rate */
static void b67_beacon_replcp(struct b67_wl *wl, struct b67_bss *bss)
{
	b67_beacon_plcp(wl, &bss->beacon);
	if (bss->beacon.written)
		b67_tpl_write(wl, B67_TPL(bss->idx), bss->beacon.tpl,
			      B67_TPL_HDR);
}

/*
 * With the MAC suspended, after b67_basic_rates() of a BSS that is on or of
 * the station interface alone: what follows a new lowest basic rate
 * (b67_basic_low()). Without hostapd's beacon_rate, the beacons' words, as at
 * a start (b67_bss_set()), and the PLCP header of each BSS's template, of one
 * whose write waits too. Stock's beacons change their rate at an up alone (its
 * rateset waits for a down: ap.md 12.6 [M]); mac80211's basic rates of a BSS
 * change while it is on, as hostapd gives them after its start
 * (NL80211_CMD_SET_BSS). Then the fixed-rate slot's record
 * (b67_txrec_load_rate_at()), but not in a visit of a scan, whose record is
 * the visited chanspec's, and the way back the channel's (b67_set_chanspec()).
 */
static void b67_basic_rates_now(struct b67_wl *wl, u32 basic_rates)
{
	const struct ieee80211_rate *was = b67_basic_low(wl), *low;
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;
	int err;

	b67_basic_rates(wl, basic_rates);
	low = b67_basic_low(wl);
	if (low == was)
		return;
	if (ap->on && !ap->bcn_rate) {
		ap->beacus = b67_beacon_us(wl, ap->beacus_len);
		b67_beacon_phy(wl);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BTSFOFF,
				b67_beacon_btsfoff(wl));
		b67_beacon_replcp(wl, ap->first);
		for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
			b67_beacon_replcp(wl, bss);
		b67_beacon_rate_said(wl, ap->first);
	}
	if (!wl->up || wl->visit || !b67_tx_enabled())
		return;
	err = b67_txrec_load_rate(wl->txrec);
	if (err)
		dev_err(&wl->core->dev, "no fixed-rate record of the lowest basic rate (%d)\n",
			err);
}

/* Of 2.4 GHz: on 5 GHz the PHY's init has set the short one */
static void b67_slot_time(struct b67_wl *wl, bool short_slot)
{
	wl->ap.short_slot = short_slot;
	b67_set_slot_time(wl, short_slot ? 9 : 20);
}

/*
 * Written: and the number of the first TBTT after the write, of the TSF, at
 * whose multiples of the interval the TBTTs are (ap.md 2.4). Its count is of
 * TBTT, or of that one if 0.
 */
static void b67_beacon_in(struct b67_wl *wl, struct b67_beacon *b, u64 tbtt)
{
	u64 tsf;

	b67_tsf_read(wl, &tsf);
	b->written = true;
	b->first = div_u64(tsf, b67_beacon_int_us(&wl->ap)) + 1;
	b->tbtt = tbtt ?: b->first;
}

/* From TSF 0 on; with the MAC suspended */
static void b67_beacon_first(struct b67_wl *wl)
{
	b67_time_lock(wl);
	b67_write32(wl, B67_MMIO_REV3PLUS_TSF_LOW, 0);
	b67_write32(wl, B67_MMIO_REV3PLUS_TSF_HIGH, 0);
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, wl->ap.beacon_int << 16);
	b67_write32(wl, B67_MMIO_TSF_CFP_START,
		    b67_beacon_int_us(&wl->ap));
	b67_time_unlock(wl);
}

/*
 * The next TBTT of that interval in TU, a multiple of it, on a MAC that runs:
 * under TBTTHOLD, the TSF kept (ap.md 2.4). Returns its number. The beacon goes
 * out @early us before it.
 */
u64 b67_tbtt_next(struct b67_wl *wl, u16 beacon_int, u32 early)
{
	u32 us = beacon_int * 1024;
	u64 tsf;

	b67_time_lock(wl);
	b67_tsf_read(wl, &tsf);
	tsf = div_u64(tsf + early, us) + 1;
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, beacon_int << 16);
	b67_write32(wl, B67_MMIO_TSF_CFP_START,
		    lower_32_bits(tsf * us - early));
	b67_time_unlock(wl);
	return tsf;
}

static void b67_beacon_int(struct b67_wl *wl, u16 beacon_int)
{
	wl->ap.beacon_int = beacon_int;
	b67_tbtt_next(wl, beacon_int, 0);
}

/*
 * Of the start of a BSS of index @idx: the mask of the BSS index, the
 * multicast cookie of @idx and the BSSes' address @addr at 0x308
 */
static void b67_bss_words(struct b67_wl *wl, unsigned int idx,
			  const u8 *addr)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BSS_MASK,
			B67_BSSES - 1);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MCASTCOOKIE(idx),
			B67_MCASTCOOKIE_NONE);
	b67_write_addr(wl, B67_SHM_SH_BSS_ADDR, addr);
}

/* The retry limits of the queues (M_AC_TXLMT) */
static void b67_txlmt_words(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < IEEE80211_NUM_ACS; i++)
		b67_shm_write16(wl, B67_SHM_SHARED,
				B67_SHM_SH_TXLMT + 2 * i, B67_TXLMT);
}

/*
 * The words of an AP's start that are not of its BSS (ap.md 3.1 step 1): SHM
 * 0x31a, the end of the templates, the mask of the BSS index, the multicast
 * cookie of the own address's index, the own address at 0x308 and the retry
 * limits (M_AC_TXLMT). The stock driver writes them in the up, with AP clear,
 * long before an AP is first set (sta-mode.md 6.1 row 13 [M], as an AP:
 * 0x324 = 0x2a00, 0x314 = 0x000f, 0x350 = 0xffff). Stock's STA up does not
 * write 0x308 or 0x314 (sta-mode.md 6.2, stock session 6b [M]); b67 writes
 * them in the up of any mode, for AP+STA. The index of 0x350 is not known;
 * that of the own address is as an AP's (b67_bss_begin()). The AP's start
 * writes them again, as before.
 */
void b67_up_words(struct b67_wl *wl)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_31A, B67_UNK_31A);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TPL_END,
			B67_TPL(B67_BSSES));
	b67_bss_words(wl, b67_bss_idx(wl->addr), wl->addr);
	b67_txlmt_words(wl);
}

/*
 * The own address blanked for the radar's hold (radar.c), as in stock's CAC
 * (phy/dfs.md 4.2 [M]): SHM 0x308-0x30c all ones and the AMT SELF entry
 * zero, so that the microcode matches no frame to it [I]. Back, as at stock's
 * ISM entry (6 [M]), the up's address; an AP's start has written its own.
 * With the MAC suspended.
 */
void b67_self_blank(struct b67_wl *wl, bool blank)
{
	static const u8 ones[ETH_ALEN] = {
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff
	};

	if (blank) {
		b67_write_addr(wl, B67_SHM_SH_BSS_ADDR, ones);
		b67_amt_write(wl, B67_AMT_SELF, NULL, 0);
	} else if (!wl->ap.on) {
		b67_write_addr(wl, B67_SHM_SH_BSS_ADDR, wl->addr);
		b67_amt_write(wl, B67_AMT_SELF, wl->addr, B67_AMT_F_SELF);
	}
}

/* What needs no suspended MAC, then what the slot of the BSS's frames needs */
static int b67_bss_begin(struct b67_wl *wl)
{
	const struct b67_bss *bss = wl->ap.first;
	struct ieee80211_vif *vif = bss->vif;
	int err;

	b67_write_addr(wl, B67_SHM_SH_MACADDR, vif->addr);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_31A, B67_UNK_31A);
	b67_write_ssid(wl, bss->idx, vif->cfg.ssid, vif->cfg.ssid_len);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TPL_END,
			B67_TPL(B67_BSSES));
	b67_bss_words(wl, bss->idx, vif->addr);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1,
			b67_shm_read16(wl, B67_SHM_SHARED,
				       B67_SHM_SH_HOSTF1) | B67_HOSTF1_BSS);
	b67_txlmt_words(wl);

	err = b67_mac_suspend(wl);
	if (err)
		return err;
	b67_beacon_phy(wl);
	b67_txrec_slot(wl->txrec, B67_TXH_SLOT_SELF);
	b67_mac_resume(wl);
	err = b67_txrec_load_rate(wl->txrec);
	b67_switch_words(wl);
	return err;
}

/* With the MAC suspended, up to its time for the first beacon */
static int b67_bss_set(struct b67_wl *wl,
		       const struct ieee80211_bss_conf *conf)
{
	const struct b67_bss *bss = wl->ap.first;
	const u8 *addr = bss->vif->addr;
	int err;

	b67_bssid_write(wl, addr);
	err = b67_txrec_bss(wl->txrec, bss->idx, bss->key, true);
	if (err)
		return err;
	b67_amt_write(wl, B67_AMT_SELF, addr, B67_AMT_F_SELF);
	b67_basic_rates(wl, conf->basic_rates);
	if (b67_band_2g(wl))
		b67_slot_time(wl, conf->use_short_slot);
	b67_shm_write_halves(wl, B67_SHM_SCRATCH, B67_SHM_SC_DTIMC, 0);
	wl->ap.dtim_period = conf->dtim_period;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_DTIMPER,
			conf->dtim_period);
	b67_beacon_phy(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BTSFOFF,
			b67_beacon_btsfoff(wl));
	b67_beacon_first(wl);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_DISCPMQ, 0);
	b67_write16(wl, B67_MMIO_PRETBTT, B67_PRETBTT_US);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PRETBTT,
			B67_PRETBTT_US);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_BEACPROMISC);
	return b67_txrec_bss(wl->txrec, bss->idx, bss->key, false);
}

/* A MAC that a failed channel switch has left suspended stays so */
static void b67_bss_end(struct b67_wl *wl)
{
	u8 idx = wl->ap.first->idx;
	int err = 0;

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MCASTCOOKIE(idx),
			B67_MCASTCOOKIE_NONE);
	if (wl->tuned)
		err = b67_mac_suspend(wl);
	if (!err)
		err = b67_txrec_bss_stop(wl->txrec);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_BEACPROMISC, 0);
	b67_write16(wl, B67_MMIO_UNK_78C, B67_UNK_78C_STOP);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP, 0);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_DISCPMQ);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, wl->filter);
	b67_amt_write(wl, B67_AMT_BSSID, NULL, 0);
	b67_amt_write(wl, B67_AMT_SELF, wl->addr, B67_AMT_F_SELF);
	b67_write_addr(wl, B67_SHM_SH_MACADDR, wl->addr);
	if (wl->tuned)
		b67_mac_resume(wl);
	b67_write_ssid(wl, idx, NULL, 0);
	if (err)
		dev_err(&wl->core->dev, "BSS not stopped in order (%d)\n",
			err);
}

/*
 * With the mutex held: the group frames of BSS for after a DTIM held by the
 * host from now on (ON), as those of a nontransmitted BSS, or no longer
 * (b67_tx_group_hold()); those held so far are dropped
 */
static void b67_bss_hold(struct b67_wl *wl, struct b67_bss *bss, bool on)
{
	if (!on && !bss->held)
		return;
	if (wl->tx)
		b67_tx_group_hold(wl->tx, bss->idx, on);
	bss->held = on;
}

/*
 * A BSS in addition to the first, in the stock driver's order: its words, then
 * its slot. The number of BSSes is lowered at the next TBTT, and the template
 * is left as it is. Its stations have left before.
 */
static void b67_mbss_end(struct b67_wl *wl, struct b67_bss *bss)
{
	struct b67_bss *tx = bss->tx;
	int err = 0;

	WRITE_ONCE(bss->on, false);
	if (tx) {
		/*
		 * Those that the host holds have no DTIM beacon left. Those that
		 * come after stay with the host up to the interface's removal:
		 * mac80211 flushes its stations at its own stop, which comes
		 * after that of its transmitted BSS (ieee80211_stop_mbssid() →
		 * cfg80211_stop_iface())
		 */
		b67_bss_hold(wl, bss, true);
		bss->group_armed = false;
		WRITE_ONCE(bss->tx, NULL);
		b67_bss_beacon_dirty(tx);
	}
	b67_shm_write16(wl, B67_SHM_SHARED,
			B67_SHM_SH_MCASTCOOKIE(bss->idx),
			B67_MCASTCOOKIE_NONE);
	b67_ssid_len(wl, bss->idx, 0, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BSS_MASK,
			B67_BSSES - 1);
	if (wl->tuned)
		err = b67_mac_suspend(wl);
	if (!err) {
		/* As a station's: the mailbox without a copy, then 0x874 */
		err = b67_txrec_sta_free(wl->txrec, bss->slot);
		if (wl->tuned)
			b67_mac_resume(wl);
	}
	b67_write_ssid(wl, bss->idx, NULL, 0);
	if (err)
		dev_err(&wl->core->dev, "BSS %u not stopped in order (%d)\n",
			bss->idx, err);
}

/*
 * Whether the BSS has a colour for the PHY, that of an AP's start or of the
 * station interface's AP. One that mac80211 has disabled (BSS Color Disabled,
 * or no HE) leaves the PHY's as it is: stock's went from one colour to the
 * next and had no other value between, at its changes too, and what it wrote
 * for its "color 0 to disable" is not known (sta-mode.md 6.2 H1.1).
 */
static bool b67_own_color(const struct ieee80211_bss_conf *conf)
{
	return conf->he_support && conf->he_bss_color.enabled;
}

/* Of a BSS that starts: no template written, no countdown, counts from 0 */
static void b67_bss_reset(struct b67_bss *bss)
{
	bss->beacon.written = false;
	bss->beacon.color_end = B67_COLOR_END_NONE;
	bss->beacon.rec_color = b67_vif_color(bss->vif);
	bss->beacon.rec_new = false;
	/* Of no countdown yet: else one of before the stop counts from its TBTT */
	bss->cntdwn = B67_CNTDWN_NONE;
	bss->updates = 0;
	bss->late = 0;
	bss->counts = 0;
	bss->groups = 0;
	bss->beacon.nontx = 0;
	bss->beacon.nontx_in = 0;
	bss->beacon.ema_period = 0;
	bss->beacon.ema_turn = 0;
	bss->beacon.profiles = 0;
	bss->group_armed = false;
	bss->group_frames = 0;
}

static void b67_mgd_block(struct b67_wl *wl, const u8 *addr);
static void b67_mgd_alone(struct b67_wl *wl);

static int b67_ap_start(struct b67_wl *wl,
			struct ieee80211_bss_conf *conf)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss = ap->first;
	const struct ieee80211_rate *rate;
	int err;

	mutex_lock(&wl->mutex);
	err = -ENETDOWN;
	if (!wl->tuned || !b67_phy_ax_cal_done(wl, wl->chanspec)) {
		dev_err(&wl->core->dev, "no beacons on chanspec 0x%04x: not calibrated (ax_cal=4 at the up)\n",
			wl->chanspec);
		goto out;
	}
	bss->idx = b67_bss_idx(bss->vif->addr);
	/* In AP+STA: see b67_apsta_refusal() */
	err = -EBUSY;
	if (wl->mgd.vif && bss->idx == b67_bss_idx(wl->mgd.vif->addr)) {
		dev_err(&wl->core->dev, "no BSS %pM: the station interface has its index, the low nibble of the address\n",
			bss->vif->addr);
		goto out;
	}
	rate = b67_beacon_rate_of(wl, conf);
	err = -EINVAL;
	if (IS_ERR(rate)) {
		dev_err(&wl->core->dev, "no BSS %pM: its beacon rate is not one legacy rate of the band\n",
			bss->vif->addr);
		goto out;
	}
	/* One of hostapd's, the band's lowest too, over the lowest basic rate */
	ap->bcn_rate = rate;
	/* For the template's rate: b67_bss_set() writes their maps */
	ap->basic_rates = conf->basic_rates;
	b67_beacon_rate_said(wl, bss);
	ap->beacon_int = conf->beacon_int;
	b67_bss_reset(bss);
	/* Its group frames go on 0x24, after a nontransmitted BSS's hold */
	b67_bss_hold(wl, bss, false);
	ap->moved = false;
	ap->due = false;
	ap->sent = U64_MAX;
	ap->acks = 0;
	ap->bsses = 1;
	ap->tbtt = 0;
	ap->dtim_tbtt = 0;
	ap->dtim_off = 0;
	ap->beacons = 0;
	ap->merged = 0;
	ap->group_tbtt = U64_MAX;
	ap->group_late = 0;
	ap->dtim_late = 0;
	ap->group_early = 0;
	ap->group_missed = 0;
	ap->dtim_kept = 0;
	ap->pmq_on = 0;
	ap->pmq_off = 0;
	ap->pmq_other = 0;
	ap->suppressions = 0;
	memset(ap->releases, 0, sizeof(ap->releases));
	ap->released = 0;
	ap->release_empty = 0;
	ap->release_unsent = 0;
	ap->release_nulls = 0;
	ap->release_awake = 0;
	ap->suppressed = -1;
	bitmap_zero(ap->dozing, B67_STAS);
	ap->dtim_pos = 0;
	ap->dtim_pos_min = U32_MAX;
	ap->dtim_pos_max = 0;
	ap->sent_pos = 0;
	ap->sent_pos_min = INT_MAX;
	ap->sent_pos_max = INT_MIN;
	/* For the first TBTT, of TSF 0 on (b67_beacon_first()) */
	err = b67_beacon_get(wl, bss->vif, &bss->beacon, 0, 1);
	if (err)
		goto out;
	ap->beacus = b67_beacon_us(wl, bss->beacon.len);
	ap->beacus_len = bss->beacon.len;
	bss->key = b67_beacon_key(&bss->beacon);

	/* b67_bss_set starts the TSF from 0: the interval ends before it */
	b67_survey_end(wl, false);
	err = b67_bss_begin(wl);
	/* The station interface's address in AP+STA, after the BSS's */
	if (!err && wl->mgd.vif)
		b67_mgd_block(wl, wl->mgd.vif->addr);
	if (!err)
		err = b67_mac_suspend(wl);
	if (!err)
		err = b67_bss_set(wl, conf);
	if (err) {
		dev_err(&wl->core->dev, "no BSS (%d)\n", err);
		b67_bss_end(wl);
		if (wl->mgd.vif)
			b67_mgd_alone(wl);
		goto out;
	}
	/*
	 * Stock wrote it in the calibration of each BSS start; the up's has
	 * the reset's (sta-mode.md 6.2 H1.1 [M], b67_phy_ax_cal_chanspec()).
	 * In AP+STA the station interface's AP's goes, with bit 4 of P 0x1320
	 * for bit 5 again, as every BSS of stock's has it (calibration.md
	 * 5.7 [M]); b67_mgd_alone() writes it back at the stop.
	 */
	b67_phy_ax_sta_color(wl, -1);
	if (b67_own_color(conf))
		b67_phy_ax_bss_color(wl, conf->he_bss_color.color);
	WRITE_ONCE(ap->on, true);
	b67_bss_beacon_dirty(bss);
	b67_ap_jobs(wl);
	b67_irq_set(wl, B67_IRQ_AP, true);
	b67_mac_resume(wl);
	b67_key_group_start(wl);
	/* mac80211's replay of a restart gives no BSS_CHANGED_HE_OBSS_PD */
	b67_sr_update(wl);
	b67_survey_begin(wl, wl->visit ? wl->visit : wl->chanspec);
	/* Its beacons start on the way back */
	if (wl->visit)
		b67_ap_hold(wl, true);
	/* After a CAC, the end of the radar's hold (phy/dfs.md 6) */
	b67_radar_apply(wl);
	dev_info(&wl->core->dev, "BSS %u: template at 0x%04x, %u bytes, TIM at %u, interval %u TU, DTIM period %u: maccontrol 0x%08x\n",
		 bss->idx, B67_TPL(bss->idx), bss->beacon.len, bss->beacon.tim,
		 ap->beacon_int, conf->dtim_period,
		 b67_read32(wl, B67_MMIO_MACCTL));
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * The beacons stop for the visits of a scan and start again back on the BSS's
 * channel (mac-bringup.md 12.1): AP is cleared with the MAC running, and set
 * with it suspended. With the mutex held and the BSS on. After a move they
 * wait for the beacon of the new channel.
 */
void b67_ap_hold(struct b67_wl *wl, bool hold)
{
	int err;

	if (hold) {
		b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP, 0);
		return;
	}
	if (wl->ap.moved)
		return;
	err = b67_mac_suspend(wl);
	if (err) {
		dev_err(&wl->core->dev, "no beacons again (%d)\n", err);
		return;
	}
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
	b67_mac_resume(wl);
}

/*
 * The BSS moves to another channel, at mac80211's channel switch (CSA): its
 * beacons stop before the switch, AP cleared with the MAC running, as for a
 * visit (mac-bringup.md 12.1) and in stock's CSA (channels.md, specE E1).
 */
void b67_ap_move(struct b67_wl *wl)
{
	b67_ap_hold(wl, true);
	wl->ap.moved = true;
}

/*
 * Of a BSS at the beacons' start after a move, with the MAC suspended: its
 * protected template again without the MME, if not of TBTT number TBTT's
 * DTIM count (b67_beacon_dtim()), as where one came before
 */
static void b67_bss_arrive(struct b67_wl *wl, struct b67_bss *bss, u64 tbtt)
{
	if (bss->beacon.written &&
	    b67_beacon_dtim(wl, bss->vif, &bss->beacon, tbtt))
		b67_beacon_write(wl, bss->idx, &bss->beacon);
}

/*
 * With the MAC suspended: the beacons again, as after each of stock's channel
 * switch announcements (channels.md, addendum specE E1): the next TBTT written
 * under TBTTHOLD, with the TSF kept, then AP set.
 */
static void b67_ap_arrive(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;
	u64 tbtt;

	tbtt = b67_tbtt_next(wl, ap->beacon_int, 0);
	b67_bss_arrive(wl, ap->first, tbtt);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		b67_bss_arrive(wl, bss, tbtt);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
	ap->moved = false;
}

/*
 * Whether a BSS is in mac80211's channel switch (CSA): the first or another
 * that is on. mac80211 switches the channel when each has finished its count,
 * and gives each its beacon of the new channel after the switch, one by one.
 */
static bool b67_ap_csa(const struct b67_ap *ap)
{
	const struct b67_bss *bss;
	unsigned int n;

	if (ap->first->vif->bss_conf.csa_active)
		return true;
	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++)
		if (bss->vif->bss_conf.csa_active)
			return true;
	return false;
}

/*
 * A BIGTK of the BSS of an AP interface (ax_bcnprot), which mac80211 keeps in
 * software (b67_key_set()): SET. Its beacons have the MME once hostapd has
 * made it the default beacon key, which mac80211 tells no driver: until an
 * image has it, the template is written for each TBTT too (b67_bcnprot()).
 * Kept over a start: hostapd can set keys before start_ap
 * (b67_key_group_early()). Gone at the stop, where mac80211 frees the BSS's
 * keys (ieee80211_stop_ap()), with no call for a key of its own.
 */
void b67_ap_bigtk(struct b67_wl *wl, struct ieee80211_vif *vif, bool set)
{
	struct b67_bss *bss = (void *)vif->drv_priv;

	if (!b67_modparam_ax_bcnprot || vif->type != NL80211_IFTYPE_AP)
		return;
	mutex_lock(&wl->mutex);
	bss->beacon.bigtk = set;
	if (!set)
		bss->beacon.prot = false;
	mutex_unlock(&wl->mutex);
}

/*
 * After the PHY's tables of the power, or a switch, with the MAC suspended and
 * the mutex held. The tables have the power of the band's lowest rate in SHM
 * 0x190, and a switch that rate's PHY control too: those of the beacons' rate
 * again, if it is another (b67_beacon_rate()). A beacon with a TPC Report
 * element (ax_tpc) is taken again at the next TBTT, with the target in force:
 * stock's first beacon with the new value came 0.26 to 1.90 s after the
 * host's change (mac/ap.md 2.7.3 [M]).
 */
void b67_ap_power(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;

	if (!ap->on)
		return;
	if (b67_beacon_rate(wl) != wl->sband.bitrates)
		b67_beacon_phy(wl);
	if (ap->first->beacon.tpc)
		b67_bss_beacon_dirty(ap->first);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.tpc)
			b67_bss_beacon_dirty(bss);
}

/*
 * After the switch of a move, with the MAC suspended: the beacons' words of the
 * channel. In mac80211's channel switch the beacons start again with the
 * beacons of the new channel, which come after; otherwise now.
 */
void b67_ap_moved(struct b67_wl *wl)
{
	b67_beacon_phy(wl);
	if (!b67_ap_csa(&wl->ap))
		b67_ap_arrive(wl);
}

/* With the MAC suspended: the template of a BSS, with its new beacon */
static void b67_bss_new_beacon(struct b67_wl *wl, struct b67_bss *bss)
{
	b67_beacon_write(wl, bss->idx, &bss->beacon);
	b67_beacon_in(wl, &bss->beacon, 0);
	bss->cntdwn = B67_CNTDWN_NONE;
	bss->updates++;
}

/*
 * mac80211's beacons of the new channel, once no BSS is in its channel switch:
 * the templates of the first BSS and of the others that are on, which still
 * have the count, then the beacons. No guard, as none goes out. One of another
 * BSS that mac80211 does not give now is written at a TBTT after.
 */
static void b67_ap_new_beacons(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss = ap->first;
	unsigned int n;
	int err;

	clear_bit(B67_AP_BEACON, &bss->dirty);
	err = b67_beacon_get(wl, bss->vif, &bss->beacon,
			     b67_timbpos_others(ap, &bss->beacon), 0);
	if (!err)
		err = b67_mac_suspend(wl);
	if (err) {
		b67_bss_beacon_dirty(bss);
		dev_err(&wl->core->dev, "no beacons on chanspec 0x%04x (%d)\n",
			wl->chanspec, err);
		return;
	}
	b67_bss_new_beacon(wl, bss);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++) {
		clear_bit(B67_AP_BEACON, &bss->dirty);
		if (b67_beacon_get(wl, bss->vif, &bss->beacon,
				   b67_timbpos_others(ap, &bss->beacon), 0)) {
			b67_bss_beacon_dirty(bss);
			continue;
		}
		b67_bss_new_beacon(wl, bss);
	}
	b67_ap_arrive(wl);
	b67_mac_resume(wl);
}

/* Once the last BSS of a channel switch has its beacon of the new channel */
static void b67_ap_csa_done(struct b67_wl *wl)
{
	if (wl->ap.moved && wl->tuned && !b67_ap_csa(&wl->ap))
		b67_ap_new_beacons(wl);
}

static void b67_free_timer(struct b67_wl *wl, u64 t);

/*
 * mac80211's beacon after a color change of the BSS of VIF, whose template has
 * B, with the new color (cfg.c ieee80211_color_change_finalize()): its write
 * with the announcement of count 0 (b67_color_end()) is at the first pass
 * where the templates are free, from the timer set now, as a count's. Not at
 * the pre-TBTT interrupt alone: it can come in the guard, and the beacon of
 * count 1 would go out again.
 */
static void b67_color_given(struct b67_wl *wl, struct ieee80211_vif *vif,
			    struct b67_beacon *b)
{
	u64 tsf;

	if (b->color_end != B67_COLOR_END_DUE ||
	    vif->bss_conf.color_change_active)
		return;
	b->color_end = B67_COLOR_END_GIVEN;
	WRITE_ONCE(wl->ap.due, true);
	b67_tsf_read(wl, &tsf);
	b67_free_timer(wl, tsf);
}

/*
 * The PHY's own colour at a change of the AP's to COLOR, for
 * b67_stas_color(), which writes it after the stations' link records, as
 * stock's handler of count 1 (ofdma-dl.md 16.16.12, sta-mode.md 6.2 H1.1
 * [M]); -1 for none, as for the same colour again. It is where the records
 * change: at the count 1 of a change (b67_color_one()), or at mac80211's
 * colour outside one, which leaves the PHY's as it is when disabled
 * (b67_own_color()). Stock was seen writing it only at a change. An MBSS's
 * colour is not the PHY's, which is the first BSS's as at the start (ap.md
 * 2.7.1 answer 20: one colour for all BSSes).
 */
static int b67_ap_color(const struct b67_wl *wl, u8 color)
{
	return color == wl->ax.color ? -1 : color;
}

/*
 * mac80211's color of the BSS of VIF, whose template has B: whether its
 * stations' records take it. Its change starts with the color disabled
 * (cfg.c ieee80211_color_change()): the records keep the one they have until
 * count 1, as the stock driver's (b67_color_one()), and the end then has the
 * one that they took. A color disabled outside a change is 0 in them, as
 * before (rates-ax.md 2).
 */
static bool b67_color_other(const struct ieee80211_vif *vif,
			    struct b67_beacon *b)
{
	u8 color = b67_vif_color(vif);
	bool taken = b->rec_new && color == b->rec_color;

	if (vif->bss_conf.color_change_active)
		return false;
	b->rec_color = color;
	b->rec_new = false;
	return !taken;
}

/* Of a BSS that is on, with the mutex held: mac80211's beacon and SSID */
static void b67_bss_changed(struct b67_wl *wl, struct b67_bss *bss,
			    u64 changed)
{
	if (changed & BSS_CHANGED_BEACON) {
		b67_ap_csa_done(wl);
		b67_color_given(wl, bss->vif, &bss->beacon);
	}
	if (changed & BSS_CHANGED_SSID)
		b67_write_ssid(wl, bss->idx, bss->vif->cfg.ssid,
			       bss->vif->cfg.ssid_len);
}

void b67_ap_changed(struct b67_wl *wl, struct ieee80211_bss_conf *conf,
		    u64 changed)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss = ap->first;

	if (changed & BSS_CHANGED_BEACON)
		b67_bss_beacon_dirty(bss);

	mutex_lock(&wl->mutex);
	if (!ap->on)
		goto out;
	b67_bss_changed(wl, bss, changed);
	if (changed & BSS_CHANGED_BEACON_INT &&
	    conf->beacon_int != ap->beacon_int)
		b67_beacon_int(wl, conf->beacon_int);
	if (changed & BSS_CHANGED_BASIC_RATES &&
	    conf->basic_rates != ap->basic_rates &&
	    wl->tuned && !b67_mac_suspend(wl)) {
		b67_basic_rates_now(wl, conf->basic_rates);
		b67_mac_resume(wl);
	}
	if (changed & BSS_CHANGED_ERP_SLOT && b67_band_2g(wl) &&
	    conf->use_short_slot != ap->short_slot &&
	    wl->tuned && !b67_mac_suspend(wl)) {
		b67_slot_time(wl, conf->use_short_slot);
		b67_mac_resume(wl);
	}
	if (changed & BSS_CHANGED_HE_BSS_COLOR &&
	    b67_color_other(bss->vif, &bss->beacon) && wl->tuned) {
		b67_stas_color(wl, b67_own_color(conf) ?
				   b67_ap_color(wl, conf->he_bss_color.color) :
				   -1);
	}
	if (changed & BSS_CHANGED_HE_OBSS_PD)
		b67_sr_update(wl);
	if (changed & B67_ERP_CHANGED && wl->tuned)
		b67_stas_erp(wl);
out:
	mutex_unlock(&wl->mutex);
}

/* Why a BSS cannot be in addition to those that are on, or NULL */
static const char *b67_mbss_refusal(struct b67_wl *wl,
				    const struct b67_bss *bss,
				    const struct ieee80211_bss_conf *conf)
{
	const struct b67_ap *ap = &wl->ap;
	const struct ieee80211_rate *rate;
	const struct b67_bss *other;
	unsigned int n;

	if (bss->idx == ap->first->idx)
		return "the first BSS has its index, the low nibble of the address";
	for (n = 0; (other = b67_bss_next_on(ap, &n)); n++) {
		if (other == bss)
			continue;
		if (bss->idx == other->idx)
			return "another BSS has its index, the low nibble of the address";
		/* SHM 0x308 has one address for them */
		if (!ether_addr_equal_masked(bss->vif->addr, other->vif->addr,
					     b67_bss_addr_mask))
			return "its address is not another BSS's but in the low nibble";
	}
	/* And for the station interface's in AP+STA (b67_apsta_refusal()) */
	if (wl->mgd.vif) {
		if (bss->idx == b67_bss_idx(wl->mgd.vif->addr))
			return "the station interface has its index, the low nibble of the address";
		if (!ether_addr_equal_masked(bss->vif->addr,
					     wl->mgd.vif->addr,
					     b67_bss_addr_mask))
			return "its address is not the station interface's but in the low nibble";
	}
	/*
	 * The registers of the TBTT and SHM 0x12 hold one interval and one
	 * DTIM period, the first BSS's, for all BSSes: at an additional BSS's
	 * start stock rewrites the one SHM 0x12 unchanged and arms the one
	 * TBTT again (ap.md 2.7.1 q11 [M]). Values of a BSS's own were not
	 * captured (there: the next session's item N23)
	 */
	if (conf->beacon_int != ap->beacon_int)
		return "its beacon interval is not the first BSS's: one TBTT serves all BSSes";
	if (conf->dtim_period != ap->dtim_period)
		return "its DTIM period is not the first BSS's: SHM 0x12 holds one for all BSSes";
	/*
	 * One PHY control of the beacons, the first BSS's, for all BSSes (ap.md
	 * 2.2): one without a rate of its own has it
	 */
	rate = b67_beacon_rate_of(wl, conf);
	if (IS_ERR(rate))
		return "its beacon rate is not one legacy rate of the band";
	if (rate && rate != b67_beacon_rate(wl))
		return "its beacon rate is not the first BSS's: one in SHM 0x98/0xcc for all BSSes";
	return NULL;
}

/*
 * Whether a BSS of index IDX, nontransmitted (NONTX) or with beacons, keeps
 * the nontransmitted BSSes that are on above those with beacons in the order
 * of the indexes. The microcode sends the templates of the number of BSSes
 * (SHM 0x30e) only: that it leaves out one above them, which is not counted
 * and whose SSID byte is 0, is known of a stopped BSS's (ap.md 2.7 [M]); one
 * below or between them is not known [U].
 */
static bool b67_nontx_order(const struct b67_ap *ap, u8 idx, bool nontx)
{
	const struct b67_bss *other;
	unsigned int n;

	if (nontx && idx < ap->first->idx)
		return false;
	for (n = 0; (other = b67_bss_next_on(ap, &n)); n++)
		if (nontx ? !other->tx && other->idx > idx :
			    other->tx && other->idx < idx)
			return false;
	return true;
}

/*
 * A BSS in addition to the first one, in the stock driver's order: its words
 * and the link record of its slot now, its template and the number of BSSes at
 * the next TBTT. The TBTT is set again, as by the stock driver. That 0x308 has
 * the address of the others with the low nibble cleared, and 0x314 the bits
 * of the index, is inferred.
 */
static int b67_mbss_start(struct b67_wl *wl, struct b67_bss *bss,
			  const struct ieee80211_bss_conf *conf)
{
	struct ieee80211_vif *vif = bss->vif;
	struct b67_ap *ap = &wl->ap;
	const char *refusal;
	u8 addr[ETH_ALEN];
	int err;

	mutex_lock(&wl->mutex);
	err = -ENETDOWN;
	if (!ap->on || !wl->tuned)
		goto out;
	bss->idx = b67_bss_idx(vif->addr);
	bss->slot = B67_SLOT_MBSS + bss->n;
	err = -EINVAL;
	refusal = b67_mbss_refusal(wl, bss, conf);
	if (!refusal && !b67_nontx_order(ap, bss->idx, false))
		refusal = "a nontransmitted BSS has a lower index, the low nibble of the address";
	if (refusal) {
		dev_err(&wl->core->dev, "no BSS %pM (interval %u TU, DTIM period %u; the first BSS's %u TU, %u): %s\n",
			vif->addr, conf->beacon_int, conf->dtim_period,
			ap->beacon_int, ap->dtim_period, refusal);
		goto out;
	}
	b67_bss_reset(bss);
	/* Its group frames go on 0x24, after a nontransmitted BSS's hold */
	b67_bss_hold(wl, bss, false);
	err = b67_beacon_get(wl, vif, &bss->beacon,
			     b67_timbpos_others(ap, &bss->beacon), 0);
	if (err)
		goto out;
	bss->key = b67_beacon_key(&bss->beacon);

	b67_write_ssid(wl, bss->idx, vif->cfg.ssid, vif->cfg.ssid_len);
	ether_addr_copy(addr, vif->addr);
	addr[ETH_ALEN - 1] &= ~(B67_BSSES - 1);
	b67_bss_words(wl, bss->idx, addr);
	err = b67_mac_suspend(wl);
	if (!err) {
		/* The last-started BSS's, as the stock driver; kept at a stop */
		ap->beacus = b67_beacon_us(wl, bss->beacon.len);
		ap->beacus_len = bss->beacon.len;
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACUS,
				ap->beacus);
		b67_txrec_slot(wl->txrec, bss->slot);
		err = b67_txrec_mbss(wl->txrec, bss->slot, bss->idx,
				     bss->key, true);
		if (!err)
			err = b67_txrec_mbss(wl->txrec, bss->slot, bss->idx,
					     bss->key, false);
		b67_mac_resume(wl);
	}
	if (err) {
		dev_err(&wl->core->dev, "no BSS %u (%d)\n", bss->idx, err);
		b67_mbss_end(wl, bss);
		goto out;
	}
	b67_beacon_int(wl, ap->beacon_int);
	WRITE_ONCE(bss->on, true);
	b67_bss_beacon_dirty(bss);
	b67_sr_update(wl);
	dev_info(&wl->core->dev, "BSS %u with BSS %u: slot 0x%02x, template at 0x%04x, %u bytes, TIM at %u\n",
		 bss->idx, ap->first->idx, bss->slot, B67_TPL(bss->idx),
		 bss->beacon.len, bss->beacon.tim);
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * The capability of the profile of BSSID index INDEX in the Multiple BSSID
 * elements of the image of B (b67_profile()). False if no profile has that
 * index.
 */
static bool b67_nontx_profile(const struct b67_beacon *b, u8 index,
			      u16 *capab)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);

	return b->len > ies &&
	       b67_profile(b->tpl + B67_TPL_HDR + ies, b->len - ies, index,
			   capab);
}

/*
 * EMA (b67_ema()) of the set of TX: why a nontransmitted BSS of it cannot be,
 * or NULL; *CAPAB its profile's capability. Its profile may be in a beacon of
 * the set other than the image's: it is looked for in mac80211's beacon of
 * all of them (ieee80211_beacon_get_template(), which puts in the Multiple
 * BSSID elements only for a caller with the offsets). hostapd gives each
 * profile a DTIM count of 0 (hostapd_eid_mbssid_elem()) and the BSS a DTIM
 * period of the periodicity where it is not a multiple of it: so each beacon
 * with its profile is its DTIM, which the release of its group frames follows
 * (b67_group_arm()), with that period only.
 */
static const char *b67_ema_refusal(struct b67_wl *wl, struct b67_bss *tx,
				   const struct ieee80211_bss_conf *conf,
				   u16 *capab)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	struct ieee80211_mutable_offsets offs = { };
	struct sk_buff *skb;
	bool found;

	if (conf->dtim_period != max_t(u8, tx->beacon.ema_period, 1))
		return "its DTIM period is not the profile periodicity of its EMA set";
	skb = ieee80211_beacon_get_template(wl->hw, tx->vif, &offs, 0);
	if (!skb)
		return "its transmitted BSS has no beacon";
	found = skb->len > ies &&
		b67_profile(skb->data + ies, skb->len - ies,
			    conf->bssid_index, capab);
	dev_kfree_skb_any(skb);
	return found ? NULL :
	       "the beacons of its transmitted BSS have no profile of its index";
}

/*
 * Why a nontransmitted BSS cannot be in its transmitted BSS's beacons, or
 * NULL; *TXP is then that BSS and *CAPAB its profile's capability. The BSSID
 * of index i of a set whose MaxBSSID indicator is n is the transmitted
 * BSSID's with its n low bits (those + i) mod 2^n (802.11 Multiple BSSID):
 * mac80211 and hostapd take the addresses as they come, so they are checked
 * here. Gated, as not known:
 * - an index below that of a BSS that beacons (b67_nontx_order());
 * - a DTIM period above 1: hostapd leaves the DTIM count of the profile's
 *   Multiple BSSID-Index element at 0 for the driver to count
 *   (hostapd_eid_mbssid_elem()), which takes a write at each TBTT, and a write
 *   after the TBTT races the beacon (ap.md 2.11 item 3). With EMA, one other
 *   than the periodicity (b67_ema_refusal()).
 * Not with ax_bcnprot: the bits of its group frames, which b67_tim_nontx()
 * puts in the TIM of the beacons, would break the MIC of a protected one.
 */
static const char *b67_nontx_refusal(struct b67_wl *wl,
				     const struct b67_bss *bss,
				     const struct ieee80211_bss_conf *conf,
				     struct b67_bss **txp, u16 *capab)
{
	const struct ieee80211_bss_conf *tx_conf;
	unsigned int ind = conf->bssid_indicator, low;
	const struct b67_ap *ap = &wl->ap;
	const char *refusal;
	u8 addr[ETH_ALEN];
	struct b67_bss *tx;

	if (!b67_modparam_ax_mbssid)
		return "multiple BSSID sets are off (ax_mbssid)";
	if (b67_modparam_ax_bcnprot)
		return "beacon protection (ax_bcnprot): no other BSS's group bits in a TIM";
	tx_conf = wiphy_dereference(wl->hw->wiphy, conf->tx_bss_conf);
	if (!tx_conf || tx_conf == conf)
		return "it has no transmitted BSS";
	tx = (void *)tx_conf->vif->drv_priv;
	if (bss == ap->first || !ap->on ||
	    (tx != ap->first && !tx->on) || tx->tx)
		return "its transmitted BSS does not beacon";
	if (!ind || ind > BITS_PER_BYTE || !conf->bssid_index ||
	    conf->bssid_index >= BIT(ind))
		return "its BSSID index is not one of the set's";
	low = BIT(ind) - 1;
	ether_addr_copy(addr, tx->vif->addr);
	addr[ETH_ALEN - 1] = (addr[ETH_ALEN - 1] & ~low) |
			     ((addr[ETH_ALEN - 1] + conf->bssid_index) & low);
	if (!ether_addr_equal(addr, bss->vif->addr))
		return "its address is not the BSSID of its index in the set";
	if (!b67_nontx_order(ap, bss->idx, true))
		return "a BSS that beacons has a higher index, the low nibble of the address";
	if (b67_ema(tx->vif)) {
		refusal = b67_ema_refusal(wl, tx, conf, capab);
		if (refusal)
			return refusal;
	} else if (conf->dtim_period != 1) {
		return "a DTIM period above 1: the DTIM count of its profile is not counted";
	} else if (!b67_nontx_profile(&tx->beacon, conf->bssid_index, capab)) {
		return "the beacon of its transmitted BSS has no profile of its index";
	}
	*txp = tx;
	return NULL;
}

/*
 * A nontransmitted BSS of a multiple BSSID set (ax_mbssid), which has no
 * beacon of its own: its profile is in the Multiple BSSID element of its
 * transmitted BSS's beacons, which mac80211 builds
 * (ieee80211_beacon_get_template()), as in mt76's and ath11k's drivers
 * (mt7996_mcu_add_beacon(), which skips it). The stock driver sends a beacon
 * for each BSS (ap.md 2.11 item 8 [M]): this is b67's own.
 * - Its words and link record are those of a BSS in addition
 *   (b67_mbss_start()), so that the microcode takes its frames as those of
 *   one (MBSS.md: AP1 [hw]). Its template, length word, SSID byte and the
 *   number of BSSes (0x30e, 0x320) are not written, nor 0x2c, the time of a
 *   beacon: the microcode sends the templates of that number only, as after
 *   a stop, where the stopped BSS's template and length word stay, 0x30e = 1
 *   and the first BSS beacons alone (ap.md 2.7 [M]). That the microcode takes
 *   its frames without them is not known (ap.md 2.7.1 q7) [U].
 * - Its group frames for stations that doze (mac80211's
 *   IEEE80211_TX_CTL_SEND_AFTER_DTIM) are held by the host
 *   (b67_tx_group_hold()), not on queue 0x24: the microcode releases a BSS's
 *   frames there with its ID word and 0x322 bit after that BSS's own DTIM
 *   beacon (ap.md 2.6, 2.7.1 q6 [M]), and it has none; with its
 *   transmitted BSS's word and bit they did not follow the beacon on
 *   hardware (MBSSID.md 7.1). Its bit in the TIM of its transmitted BSS's
 *   DTIM beacon says that it has some (b67_tim_nontx()); the host posts them
 *   once that beacon is on air (b67_group_release()).
 * - The bits of its stations that doze would be in the transmitted BSS's
 *   TIM, but mac80211 builds it of that BSS's stations only
 *   (__ieee80211_beacon_add_tim()): MBSSID.md, the mac80211 patch.
 * - Its group key, as that of any BSS in addition, stays with mac80211.
 * Its privacy, for the key word of its link record, is its profile's.
 */
static int b67_nontx_start(struct b67_wl *wl, struct b67_bss *bss,
			   const struct ieee80211_bss_conf *conf)
{
	struct ieee80211_vif *vif = bss->vif;
	struct b67_bss *tx = NULL;
	const char *refusal;
	u8 addr[ETH_ALEN];
	u16 capab = 0;
	int err;

	mutex_lock(&wl->mutex);
	err = -ENETDOWN;
	if (!wl->tuned)
		goto out;
	bss->idx = b67_bss_idx(vif->addr);
	bss->slot = B67_SLOT_MBSS + bss->n;
	err = -EINVAL;
	refusal = b67_nontx_refusal(wl, bss, conf, &tx, &capab);
	if (!refusal)
		refusal = b67_mbss_refusal(wl, bss, conf);
	if (refusal) {
		dev_err(&wl->core->dev, "no nontransmitted BSS %pM: %s\n",
			vif->addr, refusal);
		goto out;
	}
	b67_bss_reset(bss);
	bss->beacon.privacy = capab & WLAN_CAPABILITY_PRIVACY;
	bss->key = b67_beacon_key(&bss->beacon);
	bss->bssid_index = conf->bssid_index;

	b67_write_ssid(wl, bss->idx, vif->cfg.ssid, vif->cfg.ssid_len);
	ether_addr_copy(addr, vif->addr);
	addr[ETH_ALEN - 1] &= ~(B67_BSSES - 1);
	b67_bss_words(wl, bss->idx, addr);
	err = b67_mac_suspend(wl);
	if (!err) {
		b67_txrec_slot(wl->txrec, bss->slot);
		err = b67_txrec_mbss(wl->txrec, bss->slot, bss->idx,
				     bss->key, true);
		if (!err)
			err = b67_txrec_mbss(wl->txrec, bss->slot, bss->idx,
					     bss->key, false);
		b67_mac_resume(wl);
	}
	if (err) {
		dev_err(&wl->core->dev, "no BSS %u (%d)\n", bss->idx, err);
		b67_mbss_end(wl, bss);
		goto out;
	}
	b67_bss_hold(wl, bss, true);
	WRITE_ONCE(bss->tx, tx);
	WRITE_ONCE(bss->on, true);
	b67_bss_beacon_dirty(tx);
	dev_info(&wl->core->dev, "BSS %u nontransmitted, BSSID index %u of BSS %u's set of %lu: slot 0x%02x, no template\n",
		 bss->idx, bss->bssid_index, tx->idx,
		 BIT(conf->bssid_indicator), bss->slot);
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * With the mutex held: the nontransmitted BSSes of TX that are on end with it
 * in the hardware. mac80211 stops each of them itself: its stop of TX
 * (ieee80211_stop_ap()) calls ieee80211_stop_mbssid() before drv_stop_ap(),
 * which has cfg80211 stop the others of the set (cfg80211_stop_iface()), so
 * it is not told here; their stop comes after this one and finds them off
 * (b67_mbss_stop()).
 */
static void b67_nontx_end(struct b67_wl *wl, struct b67_bss *tx)
{
	struct b67_bss *bss;
	unsigned int n;

	for (n = 0; (bss = b67_bss_next_on(&wl->ap, &n)); n++) {
		if (bss->tx != tx)
			continue;
		b67_mbss_end(wl, bss);
		dev_info(&wl->core->dev, "BSS %u stopped with BSS %u, whose set it is in\n",
			 bss->idx, tx->idx);
	}
}

/* One that stops in a channel switch is not waited for */
static void b67_mbss_stop(struct b67_wl *wl, struct b67_bss *bss)
{
	mutex_lock(&wl->mutex);
	if (bss->on) {
		b67_nontx_end(wl, bss);
		b67_mbss_end(wl, bss);
		dev_info(&wl->core->dev, "BSS %u stopped: %u template updates, %u put off, %u counts written alone\n",
			 bss->idx, bss->updates, bss->late, bss->counts);
		b67_ap_csa_done(wl);
		b67_sr_update(wl);
	}
	mutex_unlock(&wl->mutex);
}

/* What is of the radio stays the first BSS's */
static void b67_mbss_changed(struct b67_wl *wl, struct b67_bss *bss,
			     u64 changed)
{
	if (changed & BSS_CHANGED_BEACON)
		b67_bss_beacon_dirty(bss);
	mutex_lock(&wl->mutex);
	if (bss->on) {
		b67_bss_changed(wl, bss, changed);
		if (changed & BSS_CHANGED_HE_BSS_COLOR &&
		    b67_color_other(bss->vif, &bss->beacon) && wl->tuned)
			b67_stas_color(wl, -1);
		if (changed & BSS_CHANGED_HE_OBSS_PD)
			b67_sr_update(wl);
		if (changed & B67_ERP_CHANGED && wl->tuned)
			b67_stas_erp(wl);
	}
	mutex_unlock(&wl->mutex);
}

/* No rate masked out: of a new AP or station interface, before its mask */
static void b67_mask_none(struct b67_wl *wl)
{
	memset(&wl->ap.mask, 0xFF, sizeof(wl->ap.mask));
}

/* With the mutex held: the BSS of @vif in addition, off, at mbss[@n] */
static void b67_mbss_add(struct b67_wl *wl, struct ieee80211_vif *vif, u8 n)
{
	struct b67_bss *bss = (void *)vif->drv_priv;

	bss->vif = vif;
	bss->n = n;
	bss->on = false;
	WRITE_ONCE(bss->tx, NULL);
	bss->dirty = 0;
	wl->ap.mbss[n] = bss;
}

/* With the mutex held: the interface of a BSS that is off becomes the first */
static void b67_vif_first(struct b67_wl *wl, struct b67_bss *bss)
{
	struct b67_bss *first = wl->ap.first;
	u8 n = bss->n;

	wl->ap.mbss[n] = NULL;
	wl->ap.first = bss;
	b67_mask_none(wl);
	if (first)
		b67_mbss_add(wl, first->vif, n);
}

static u16 b67_bsses(const struct b67_ap *ap);

/*
 * Of the BSSes that are on with beacons of their own, that of the lowest
 * index, or NULL: the one that becomes the first (b67_ap_takeover())
 */
static struct b67_bss *b67_bss_next_first(const struct b67_ap *ap)
{
	struct b67_bss *bss, *low = NULL;
	unsigned int n;

	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (!low || bss->idx < low->idx)
			low = bss;
	return low;
}

/*
 * With the mutex held: mac80211 is told to stop BSS, which b67 has ended,
 * unless it is a nontransmitted one, which mac80211 stops with its
 * transmitted BSS (b67_nontx_end())
 */
static void b67_bss_stop_iface(struct b67_wl *wl, struct b67_bss *bss,
			       bool nontx, const struct b67_bss *with)
{
	if (nontx)
		return;
	cfg80211_stop_iface(wl->hw->wiphy, ieee80211_vif_to_wdev(bss->vif),
			    GFP_KERNEL);
	dev_warn(&wl->core->dev, "BSS %u stopped with BSS %u\n", bss->idx,
		 with->idx);
}

/*
 * The AP stops: the BSSes in addition that are on end with the first, and
 * mac80211 is told to stop them (b67_bss_stop_iface()); then the first. The
 * way of the first BSS's stop when no other one can take its place
 * (b67_ap_takeover()). STOPPING is the BSS of mac80211's stop: if a takeover
 * that failed has made another one the first, mac80211 is told to stop that
 * one too. With the mutex held.
 */
static void b67_ap_end(struct b67_wl *wl, struct b67_bss *stopping)
{
	struct b67_ap *ap = &wl->ap;
	bool others = false, nontx;
	struct b67_bss *bss;
	unsigned int n;

	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++) {
		nontx = !!bss->tx;
		b67_mbss_end(wl, bss);
		b67_bss_stop_iface(wl, bss, nontx, ap->first);
		others = true;
	}
	/* As the next TBTT would have it */
	if (others) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS, 1);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS2, 1);
	}
	WRITE_ONCE(ap->on, false);
	b67_irq_set(wl, B67_IRQ_AP, false);
	b67_bss_end(wl);
	if (ap->first != stopping)
		b67_bss_stop_iface(wl, ap->first, false, stopping);
	if (wl->mgd.vif)
		b67_mgd_alone(wl);
	b67_sr_update(wl);
	bss = ap->first;
	dev_info(&wl->core->dev, "BSS %u stopped: %u TBTT and %u DTIM_TBTT interrupts, %u beacons sent, %u TBTTs merged, %u template updates, %u put off, %u counts written alone\n",
		 bss->idx, ap->tbtt, ap->dtim_tbtt, ap->beacons, ap->merged,
		 bss->updates, bss->late, bss->counts);
}

/*
 * The first BSS stops while BSS, which has beacons of its own, is on: BSS
 * becomes the first, and the others stay, all with their stations. mac80211
 * and hostapd see the first BSS's stop alone. The stock driver's way is not
 * known: its first BSS never went down while another one was up (ap.md
 * 2.7.1 q13 [U]). Here each write is one that b67 has for the same purpose:
 * - The first BSS's words become BSS's, as at an AP's start (b67_bss_begin(),
 *   b67_bss_set(); ap.md 3.1, 3.3, 3.5 [M]): the own address at SHM 0x388,
 *   the BSSID at SHM 0x456 and AMT[0x3e], AMT[0x3f], the link record of slot
 *   0x3f in 64 bytes and at the end in 48, the basic rates and the slot time
 *   of BSS. The interval and the DTIM period are the old first's
 *   (b67_mbss_refusal()), and so are the radio's words (the TBTT, the
 *   pre-TBTT, the beacon PHY, SHM 0x1c, the host flags): they stay, and so do
 *   the DTIM count and the TSF, which the other BSSes' stations have. SHM
 *   0x308 has the block of the BSSes in addition and stays, as after their
 *   stop (ap.md 2.7.1 q9 [M]).
 * - BSS's slot as a BSS in addition is released as at its stop (mailbox
 *   without a copy, ap.md 2.7 [M]), once its stations' link records have the
 *   form of the first BSS's (b67_stas_rebss(); ap.md 3.5, 5.1 [M]). Its R6
 *   SSID entry, multicast cookie, template, length word and SSID byte stay:
 *   they are of its index, and the first BSS's are where its index has them.
 * - The words of the old first's index end as those of a BSS in addition at
 *   its stop (b67_mbss_end(); ap.md 2.7 [M]): the cookie 0xffff, the SSID
 *   byte 0 and the R6 entry cleared; its template and length word stay.
 * - The beacons stop meanwhile as for a channel switch, which keeps the BSSes
 *   and their stations (channels.md specE E1 [M]): AP cleared with the MAC
 *   running (b67_ap_hold()); then, with it suspended, the words above and the
 *   number of BSSes (SHM 0x30e, 0x320) without the old first, the next TBTT
 *   under TBTTHOLD with the TSF kept, and AP set (b67_ap_arrive()). So the
 *   microcode starts again with all of the first BSS's words of BSS: what it
 *   takes the first BSS's index from is not known [U]. A TBTT in that time
 *   has no beacons [I]. In a scan's visit, or while the beacons wait for a
 *   switch's new channel, AP stays clear: those set it again.
 * - BSS is that of the lowest index (b67_bss_next_first()), so that the
 *   others are above the first, as in every run with several BSSes (MBSS.md:
 *   4 first, 5 and 6 in addition [hw]); whether the microcode needs that is
 *   not known [U]. Its nontransmitted BSSes stay, above it (b67_nontx_order()).
 * Its template is not written again: it is at the address of its index. Its
 * group key stays with mac80211 (b67_key_set()) until the next one, which
 * goes to the hardware as the first BSS's; the key word of its record is
 * that of a BSS whose group key is not in the hardware (b67_beacon_key()).
 * The PHY's colour becomes BSS's, as at a change (b67_stas_color()); the
 * rate mask, the first BSS's, is none (b67_vif_first()). DL OFDMA, of the
 * first BSS's stations, looks at those of BSS after it, as after any stop
 * (b67_bss_down()). Not with the MAC that a failed channel switch has left
 * suspended (the old way then, b67_ap_end()). With the mutex held; not 0 if
 * it did not end in order.
 */
static int b67_ap_takeover(struct b67_wl *wl, struct b67_bss *bss)
{
	const struct ieee80211_bss_conf *conf = &bss->vif->bss_conf;
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *old = ap->first;
	struct b67_rc_mask mask = ap->mask;
	bool hold = !wl->visit && !ap->moved;
	u8 idx = old->idx, slot = bss->slot;
	u64 start = ktime_get_ns(), us;
	int err, stas, color;

	if (!wl->tuned)
		return -ENETDOWN;
	if (hold)
		b67_ap_hold(wl, true);
	err = b67_mac_suspend(wl);
	if (err)
		return err;
	/* The old first in addition and off, where BSS was in mbss[] */
	b67_vif_first(wl, bss);
	WRITE_ONCE(bss->on, false);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MCASTCOOKIE(idx),
			B67_MCASTCOOKIE_NONE);
	b67_ssid_len(wl, idx, 0, 0);
	b67_write_addr(wl, B67_SHM_SH_MACADDR, bss->vif->addr);
	b67_bssid_write(wl, bss->vif->addr);
	err = b67_txrec_bss(wl->txrec, bss->idx, bss->key, true);
	b67_amt_write(wl, B67_AMT_SELF, bss->vif->addr, B67_AMT_F_SELF);
	b67_basic_rates_now(wl, conf->basic_rates);
	if (b67_band_2g(wl))
		b67_slot_time(wl, conf->use_short_slot);
	stas = err ?: b67_stas_rebss(wl, bss);
	/* After an error too: the AP stops then, BSS with it */
	err = b67_txrec_sta_free(wl->txrec, slot);
	ap->bsses = b67_bsses(ap);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS, ap->bsses);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS2, ap->bsses);
	if (hold)
		b67_ap_arrive(wl);
	if (stas >= 0 && !err)
		err = b67_txrec_bss(wl->txrec, bss->idx, bss->key, false);
	b67_mac_resume(wl);
	us = div_u64(ktime_get_ns() - start, NSEC_PER_USEC);
	b67_write_ssid(wl, idx, NULL, 0);
	if (stas < 0 || err) {
		dev_err(&wl->core->dev, "BSS %u not the first in order (%d)\n",
			bss->idx, stas < 0 ? stas : err);
		return stas < 0 ? stas : err;
	}

	color = b67_own_color(conf) ?
		b67_ap_color(wl, conf->he_bss_color.color) : -1;
	if (color >= 0)
		b67_stas_color(wl, color);
	if (memcmp(&mask, &ap->mask, sizeof(mask)))
		b67_stas_rates(wl);
	b67_ap_csa_done(wl);
	b67_sr_update(wl);
	dev_info(&wl->core->dev, "BSS %u stopped: %u template updates, %u put off, %u counts written alone; BSS %u is the first now, with %d stations, %u BSSes beaconing, in %llu us\n",
		 idx, old->updates, old->late, old->counts, bss->idx, stas,
		 ap->bsses, us);
	return 0;
}

/*
 * The first BSS stops. Its nontransmitted BSSes end with it (b67_nontx_end()).
 * Another BSS that is on with beacons of its own takes its place
 * (b67_ap_takeover()); else the AP stops, with any others (b67_ap_end()).
 */
static void b67_ap_stop(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *first, *next;

	mutex_lock(&wl->mutex);
	if (ap->on) {
		first = ap->first;
		b67_nontx_end(wl, first);
		next = b67_bss_next_first(ap);
		if (!next || b67_ap_takeover(wl, next))
			b67_ap_end(wl, first);
	}
	mutex_unlock(&wl->mutex);
}

/* The first AP interface is that of the first BSS, the others are in addition */
int b67_vif_add(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	struct b67_bss *bss = (void *)vif->drv_priv;
	unsigned int n;
	int err = -EBUSY;

	mutex_lock(&wl->mutex);
	/* With a station interface in AP+STA only: see b67_mgd_add() */
	if (wl->mgd.vif && !wl->apsta)
		goto out;
	/* Of a restart's replay too: b67_tx_init() has cleared the holds */
	bss->held = false;
	err = 0;
	if (!wl->ap.first) {
		bss->vif = vif;
		wl->ap.first = bss;
		b67_mask_none(wl);
		goto out;
	}
	for (n = 0; n < B67_MBSS && wl->ap.mbss[n]; n++)
		;
	err = -EBUSY;
	if (n == B67_MBSS)
		goto out;
	b67_mbss_add(wl, vif, n);
	err = 0;
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/* mac80211 has stopped it: another one that is off becomes the first */
void b67_vif_remove(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	struct b67_bss *bss = (void *)vif->drv_priv;
	unsigned int n;

	mutex_lock(&wl->mutex);
	b67_bss_hold(wl, bss, false);
	if (wl->ap.first == bss) {
		wl->ap.first = NULL;
		wl->ap.key_early = NULL;
		for (n = 0; n < B67_MBSS; n++) {
			if (wl->ap.mbss[n] && !wl->ap.mbss[n]->on) {
				b67_vif_first(wl, wl->ap.mbss[n]);
				break;
			}
		}
	} else if (bss->vif == vif && wl->ap.mbss[bss->n] == bss) {
		wl->ap.mbss[bss->n] = NULL;
	}
	mutex_unlock(&wl->mutex);
}

/* One that starts while the first BSS is off becomes the first */
int b67_vif_start(struct b67_wl *wl, struct ieee80211_vif *vif,
		  struct ieee80211_bss_conf *conf)
{
	struct b67_bss *bss = (void *)vif->drv_priv;

	if (conf->nontransmitted)
		return b67_nontx_start(wl, bss, conf);
	mutex_lock(&wl->mutex);
	/*
	 * Not while the first has a group key of before its start
	 * (b67_key_group_early()), which is of that BSS: b67_mbss_start()
	 * refuses it
	 */
	if (bss != wl->ap.first && !wl->ap.on && !wl->ap.key_early)
		b67_vif_first(wl, bss);
	else if (bss != wl->ap.first && !wl->ap.on)
		dev_err(&wl->core->dev, "no BSS %pM before the first, %pM, which has a group key\n",
			vif->addr, wl->ap.first->vif->addr);
	mutex_unlock(&wl->mutex);
	if (bss == wl->ap.first)
		return b67_ap_start(wl, conf);
	return b67_mbss_start(wl, bss, conf);
}

/* Whether the BSS of @vif is on: the first's or another's */
bool b67_vif_on(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	const struct b67_bss *bss = (void *)vif->drv_priv;
	bool on;

	mutex_lock(&wl->mutex);
	on = bss == wl->ap.first ? wl->ap.on : bss->on;
	mutex_unlock(&wl->mutex);
	return on;
}

void b67_vif_stop(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	if ((void *)vif->drv_priv == wl->ap.first)
		b67_ap_stop(wl);
	else
		b67_mbss_stop(wl, (void *)vif->drv_priv);
}

void b67_vif_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed)
{
	if ((void *)vif->drv_priv == wl->ap.first)
		b67_ap_changed(wl, conf, changed);
	else
		b67_mbss_changed(wl, (void *)vif->drv_priv, changed);
}

/*
 * The station interface (sta-mode.md). No capture is of a STA: what is done
 * here is the AP's mechanics [M, as an AP], with what a STA needs otherwise
 * inferred [I], and the safe path where it is not known [U]. The MAC stays as
 * before a BSS (ap.md 3.2): INFRA set and AP clear, as in the stock driver's
 * scan visits (row 1 [I]; 6.1 row 1 [M], as an AP: 0x0c120403); WAKE set, as
 * there is no power save (rows 14 to 16 [U], S-6). DISCARD_PMQ stays set: the
 * stock driver clears it while an AP or a visit runs (6.1 row 1 [M], as an
 * AP), but a STA's is not known, and the PMQ is of an AP's clients, whose
 * power save it reports (row 1 [I]; S-1). b43 and brcmsmac keep it set in STA
 * mode [public]. Its entries are popped all the same (b67_ap_pmq()). Neither
 * the TBTT nor the DTIM, the pre-TBTT, the TSF offset of SHM 0x1c or a template
 * is set up, and the TBTT interrupts stay off: they are of an AP's beacons and
 * of power save (rows 5 and 6 [U]; 6.1 rows 2 and 12). The TSF is the
 * microcode's: it adopts the AP's at the first beacon of the BSS after a join,
 * and the host writes none (row 5 [hw], S-2), as a write on top of the
 * microcode's makes the TSF oscillate.
 */

static bool modparam_ax_sta_promisc = true;
module_param_named(ax_sta_promisc, modparam_ax_sta_promisc, bool, 0644);
MODULE_PARM_DESC(ax_sta_promisc,
		 "802.11ax: an associated station interface receives all frames, from its next association or filter change (default on)");

/*
 * The own address where an AP's start has its own: SHM 0x388, as
 * b67_bss_begin(), SHM 0x308 and AMT[0x3f] (ap.md 3.1 steps 1 and 3, 3.3
 * [M], as an AP). That a STA has the same is inferred [I]. The other words of
 * step 1 that are not of beacons are the up's (b67_up_words()). With the MAC
 * suspended.
 */
static void b67_mgd_addr(struct b67_wl *wl, const u8 *addr)
{
	b67_write_addr(wl, B67_SHM_SH_MACADDR, addr);
	b67_write_addr(wl, B67_SHM_SH_BSS_ADDR, addr);
	b67_amt_write(wl, B67_AMT_SELF, addr, B67_AMT_F_SELF);
}

/*
 * The AP's address as the BSSID, or none: AMT[0x3e] (attr 0x8002) and SHM
 * 0x456, which have an AP's own from its start and are zero after the PHY init
 * (ap.md 3.3 [M], as an AP). A STA's AP there is inferred from the public
 * drivers (sta-mode.md row 3 [I]: brcmsmac writes the BSSID there in STA mode);
 * whether the microcode wants more for the frames of the BSS is not known
 * (S-3). Once associated, as the stock driver's join: the row's per-slot word
 * SHM 0x15d4 = 4, then the row with attr 0x800e (bits 1, 2, 3, 15), never
 * written back (sta-mode.md 6.2 "Stock session 6b" join steps 3-4 and "Bit 19
 * as a station" [M]; their meaning [U]). With the MAC suspended.
 */
static void b67_mgd_bssid(struct b67_wl *wl, const u8 *bssid)
{
	if (bssid && is_zero_ether_addr(bssid))
		bssid = NULL;
	if (bssid && wl->mgd.on) {
		b67_shm_write16(wl, B67_SHM_SHARED,
				B67_SHM_SH_STA_UNK(B67_AMT_BSSID), 4);
		b67_amt_write(wl, B67_AMT_BSSID, bssid, B67_AMT_F_BSSID_STA);
		b67_write_addr(wl, B67_SHM_SH_BSSID, bssid);
		return;
	}
	b67_bssid_write(wl, bssid);
}

/*
 * The own address, if not NULL, and the BSSID, of a core that is up; with the
 * mutex held. A MAC that a failed switch has left suspended stays so.
 */
static void b67_mgd_write(struct b67_wl *wl, const u8 *addr,
			  const u8 *bssid)
{
	bool suspended;

	if (!wl->up)
		return;
	suspended = wl->tuned && !b67_mac_suspend(wl);
	if (addr)
		b67_mgd_addr(wl, addr);
	b67_mgd_bssid(wl, bssid);
	if (suspended)
		b67_mac_resume(wl);
}

/*
 * The receive filter bits of the station interface, which b67_filter_update()
 * adds. Which bits pass the beacons and group frames of its BSS is not known
 * (rows 2 and 21 [U], S-1): the beacons of all BSSes pass, as for a scan, and
 * with ax_sta_promisc all frames once it is associated. mac80211 keeps those of
 * its BSS.
 */
u32 b67_mgd_filter(const struct b67_wl *wl)
{
	if (!wl->mgd.vif)
		return 0;
	/*
	 * Associated: no BEACPROMISC, as the stock driver's 0x40020403 (sta-mode.md
	 * 6.2 "Bit 19 as a station" [M]); mac80211's scans add it (FIF_BCN_PRBRESP_PROMISC)
	 */
	if (!wl->mgd.on)
		return B67_MACCTL_BEACPROMISC;
	return modparam_ax_sta_promisc ? B67_MACCTL_PROMISC : 0;
}

/*
 * AP+STA (FULLAX G10, ax_apsta, wl->apsta): the station interface with the AP
 * interfaces, on their channel (one channel in the combination). While a BSS
 * is on, the MAC is the AP's: maccontrol's AP bit (ap.md 3.2), the TBTT and
 * the TSF of its beacons, the own address at SHM 0x388 and AMT[0x3f], the
 * BSSID at AMT[0x3e] and SHM 0x456, the response words of the basic rates, the
 * slot time and the PHY's colours stay the first BSS's (that of the station
 * interface's AP none): the station interface writes none of them then, and
 * its own once the BSSes stop
 * (b67_mgd_alone()). Its address is one of the block of SHM 0x308 and the mask
 * 0x314 = 0x000f, as those of the BSSes in addition to the first (ap.md 2.7
 * [I]; 2.7.1 q7 and q8, [hw] for addresses of BSSes that are on), with an
 * index, the low nibble, that is no BSS's (b67_apsta_refusal()). Not known
 * [U]: whether the microcode acknowledges and passes the frames to an address
 * of the block whose index is no BSS's; whether it passes the From DS frames
 * of the station's AP with AP set; whether it adopts the TSF of the
 * station's AP with AP set (sta-mode.md row 5 [hw] is of a STA alone; the
 * BSSID it would compare is the BSS's own here). The stock driver's AP+STA was
 * not captured (ap.md 12.1: apsta 0; S4). The beacons of the station's AP pass
 * with the AP's BEACPROMISC, and its other frames with ax_sta_promisc.
 */

/* The block of SHM 0x308: @addr without its low nibble, as b67_mbss_start() */
static void b67_mgd_block(struct b67_wl *wl, const u8 *addr)
{
	u8 block[ETH_ALEN];

	if (!wl->up)
		return;
	ether_addr_copy(block, addr);
	block[ETH_ALEN - 1] &= ~(B67_BSSES - 1);
	b67_write_addr(wl, B67_SHM_SH_BSS_ADDR, block);
}

/*
 * Why the station interface of address @addr cannot be with the AP
 * interfaces, or NULL; with the mutex held. Its index is not the first BSS's,
 * and its address is in the block of the BSSes in addition that are on, of
 * another index (b67_mbss_refusal() for those that start after it).
 */
static const char *b67_apsta_refusal(const struct b67_wl *wl, const u8 *addr)
{
	const struct b67_ap *ap = &wl->ap;
	const struct b67_bss *bss;
	unsigned int n;

	if (b67_bss_idx(addr) == b67_bss_idx(ap->first->vif->addr))
		return "the first BSS has its index, the low nibble of the address";
	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++) {
		if (b67_bss_idx(addr) == bss->idx)
			return "a BSS has its index, the low nibble of the address";
		if (!ether_addr_equal_masked(addr, bss->vif->addr,
					     b67_bss_addr_mask))
			return "its address is not a BSS's in addition but in the low nibble";
	}
	return NULL;
}

/*
 * The station interface's words as alone (b67_mgd_add(), b67_mgd_changed()),
 * after the BSSes' stop in AP+STA; with the mutex held. A MAC that a failed
 * switch has left suspended stays so. With ax_staps the TBTTs are the
 * BSS's: the next IEEE80211_CONF_PS writes them anew (b67_mgd_tbtt()), and
 * the ticks wait for that.
 */
static void b67_mgd_alone(struct b67_wl *wl)
{
	struct ieee80211_vif *vif = wl->mgd.vif;
	struct ieee80211_bss_conf *conf = &vif->bss_conf;

	if (b67_modparam_ax_staps && wl->mgd.ps.tbtt) {
		wl->mgd.ps.tbtt = false;
		b67_irq_set(wl, B67_IRQ_STA_TBTT, false);
	}
	if (!wl->up)
		return;
	b67_mgd_write(wl, vif->addr, conf->bssid);
	if (wl->tuned && !b67_mac_suspend(wl)) {
		b67_basic_rates_now(wl, conf->basic_rates);
		if (b67_band_2g(wl))
			b67_slot_time(wl, conf->use_short_slot);
		if (vif->cfg.assoc && b67_own_color(conf))
			b67_phy_ax_sta_color(wl, conf->he_bss_color.color);
		b67_mac_resume(wl);
	}
	b67_filter_update(wl);
}

/*
 * Power save of the station interface, with ax_staps (FULLAX G8): mac80211's
 * dynamic power save of PS_NULLFUNC_STACK, as ath9k's. mac80211 sends a Null
 * of PM 1 and, once it is acknowledged, sets IEEE80211_CONF_PS; at a frame
 * to send, or a TIM with the AID, it clears it, with a Null of PM 0 for the
 * TIM; with no dynamic timeout it sends a PS-Poll for the TIM instead. The
 * stock driver as a STA (sta-mode.md 6.2 "Stock session 6c" and "Stock
 * session 6d" [M]):
 * - The doze bit is maccontrol's HPS, bit 25: set before a Null of PM 1 and
 *   cleared before one of PM 0, 176 and 88 us before their post. WAKE, bit
 *   26, is set from HPS to the status of the Null of PM 1.
 * - The PM bit of the buffers is 0, of Nulls and PS-Polls alike, and bit 3
 *   of a TX status is set exactly while HPS is: the microcode sets the PM bit
 *   on air from HPS in the frames queued under it, and responses have PM 0
 *   ("Stock session 6e" and "Stock session 6f" [M]). Whether it clears one
 *   that a buffer has with HPS clear is not known. mac80211's Nulls and
 *   PS-Polls keep the bit as its state is: one of PM 1 is posted with HPS
 *   set only, so its bit is HPS's, and mac80211 takes a Null's status for
 *   its power save by that bit (__ieee80211_tx_status()), as
 *   b67_mgd_ps_status() does.
 * - A PS-Poll goes after the beacon with the AID's TIM bit, on 0x21, with
 *   WAKE set first and cleared after the next beacon.
 * - Once associated it writes the AP's TBTTs (b67_mgd_tbtt()). It takes
 *   interrupt bit 19 alone, at the TBTT after each beacon of DTIM count 0,
 *   and zeroes SHM 0x30e, 0x320 and 0x322 then (the STA tick), with no WAKE;
 *   with a DTIM period of 1 that is each TBTT, and the beacon's RX interrupt
 *   follows about 1.1 ms later, dozing too ("Stock session 6f", Q-PS11).
 * - It receives every beacon, of any DTIM count, whatever the listen
 *   interval that it gives, and the group frames after a DTIM beacon, with
 *   HPS set and WAKE clear ("Stock session 6f", G8 and the group frames).
 * Here the work writes HPS and WAKE before the Nulls and PS-Polls that it
 * posts, as maccontrol is written with the mutex held; mac80211 waits for a
 * Null's status before it sets IEEE80211_CONF_PS (b67_op_flush() runs the
 * work first). HPS follows the PM bit of the last Null, and is set while
 * IEEE80211_CONF_PS is; WAKE is set unless IEEE80211_CONF_PS is, and while the
 * AP's TBTTs are not written, while a BSS is on, while a PS-Poll is out, from
 * the tick of a TBTT that may be a DTIM's to the last group frame after its
 * beacon (b67_mgd_ps_tick(), as ath9k), and while the station interface has a
 * TDLS peer: mac80211 keeps no TDLS peer from its power save, and a peer
 * cannot know that it dozes. Not known [U]: the IndQSel walk of the stock
 * driver at PM 1 and PM 0; what more of its set-up the microcode needs for
 * the group frames after a DTIM without a WAKE (v1 of this, without the
 * wake from the tick, lost some with an AP of DTIM period 1); whether it
 * dozes between the beacons; what the STA tick's words are for, and HOSTF1
 * bit 2 of a STA.
 */

/* Whether the station interface has a TDLS peer; with the mutex held */
static bool b67_mgd_tdls(const struct b67_wl *wl)
{
	unsigned int slot;

	for (slot = 0; slot < B67_STAS; slot++)
		if (wl->ap.sta[slot] && wl->ap.sta[slot]->tdls)
			return true;
	return false;
}

/*
 * WAKE: whether the MAC is to stay awake. A BSS that is on never dozes:
 * mac80211 may keep IEEE80211_CONF_PS on after an AP interface comes up, as
 * ieee80211_recalc_ps() counts only those that run.
 */
static bool b67_mgd_ps_awake(const struct b67_wl *wl)
{
	const struct b67_mgd_ps *ps = &wl->mgd.ps;

	return !ps->conf || !ps->tbtt || READ_ONCE(wl->ap.on) ||
	       READ_ONCE(ps->flags) & (BIT(B67_PS_POLL) | BIT(B67_PS_BEACON) |
				       BIT(B67_PS_CAB)) ||
	       b67_mgd_tdls(wl);
}

/*
 * Of b67_mac_resume(), which leaves WAKE as its suspend set it unless this is
 * true: so the add of a TDLS peer (b67_sta_add()) has WAKE
 */
bool b67_mgd_ps_doze(const struct b67_wl *wl)
{
	return b67_modparam_ax_staps && !b67_mgd_ps_awake(wl);
}

/* HPS and WAKE as they are to be; with the mutex held */
static void b67_mgd_ps_apply(struct b67_wl *wl)
{
	struct b67_mgd_ps *ps = &wl->mgd.ps;
	u32 macctl, bits = 0;

	if (!wl->up)
		return;
	if (ps->hps)
		bits |= B67_MACCTL_HPS;
	if (b67_mgd_ps_awake(wl))
		bits |= B67_MACCTL_AWAKE;
	macctl = b67_read32(wl, B67_MMIO_MACCTL);
	if ((macctl & (B67_MACCTL_HPS | B67_MACCTL_AWAKE)) == bits)
		return;
	if (macctl & B67_MACCTL_AWAKE && !(bits & B67_MACCTL_AWAKE))
		ps->dozes++;
	b67_write32(wl, B67_MMIO_MACCTL,
		    (macctl & ~(B67_MACCTL_HPS | B67_MACCTL_AWAKE)) | bits);
}

void b67_mgd_ps_update(struct b67_wl *wl)
{
	b67_mgd_ps_apply(wl);
}

/*
 * SHM 0x12, the DTIM period, of the station interface's AP: that of its last
 * beacon (b67_mgd_ps_beacon()), or 1 while none has been seen since the
 * association. The stock driver as a STA writes its AP's, 3 with an AP of
 * DTIM period 3 and 1 with one of 1, at the first frame after the join, and
 * never after (sta-mode.md 6.2 "Stock session 6f", Q-PS6, and "Station
 * beacon delivery" [M]). With the mutex held.
 */
static void b67_mgd_ps_period(struct b67_wl *wl)
{
	struct b67_mgd_ps *ps = &wl->mgd.ps;
	u8 period;

	spin_lock_bh(&ps->lock);
	period = ps->dtim_period ?: 1;
	spin_unlock_bh(&ps->lock);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_DTIMPER, period);
}

/*
 * The TBTTs of the station interface's AP, before its first doze of an
 * association, as the stock driver's join (sta-mode.md 6.2 "Stock session
 * 6b", items 4, 7 and 8 [M]): under TBTTHOLD 0x188 the interval << 16 and
 * 0x18c the next TBTT, a multiple of the interval of the TSF, which the
 * microcode has taken from the AP's beacons (row 5 [hw]); 0x712 and SHM 0x96
 * 0x200 ("Station beacon delivery", the join burst [M]), and SHM 0x12 the
 * AP's DTIM period (b67_mgd_ps_period()). They follow a beacon of the
 * association, as the stock driver's at its first beacon after the join
 * (6d [M]): the TSF starts again at the join (b67_mgd_tsf_restart()), and
 * the microcode has the AP's from that beacon. mac80211 sets
 * IEEE80211_CONF_PS once it has a beacon of the AP, which may be the scan's:
 * with none of the association yet, the first one's work writes them
 * (B67_PS_TBTT). The stock driver wrote the TSF there too, once, a value
 * 5.2 ms ahead of its read [M], which is not done here: why is not known.
 * Then the ticks. With the mutex held, on a MAC that runs, with no BSS on.
 */
static void b67_mgd_tbtt(struct b67_wl *wl)
{
	u16 beacon_int = wl->mgd.vif->bss_conf.beacon_int;

	if (!beacon_int)
		return;
	b67_tbtt_next(wl, beacon_int, 0);
	b67_write16(wl, B67_MMIO_PRETBTT, B67_PRETBTT_STA_US);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PRETBTT,
			B67_PRETBTT_STA_US);
	b67_mgd_ps_period(wl);
	wl->mgd.ps.tbtt = true;
	b67_irq_set(wl, B67_IRQ_STA_TBTT, true);
}

/*
 * At the association, the leave, and the interface's add and remove: no doze,
 * and the TBTTs as unassociated, unless a BSS has them (sta-mode.md 6.2
 * "Stock session 6b", the leave's item 5 [M]). With the mutex held.
 */
static void b67_mgd_ps_reset(struct b67_wl *wl)
{
	struct b67_mgd_ps *ps = &wl->mgd.ps;

	if (ps->tbtt && wl->up && !wl->ap.on) {
		b67_irq_set(wl, B67_IRQ_STA_TBTT, false);
		b67_write32(wl, B67_MMIO_TSF_CFP_REP, B67_TSF_CFP_REP);
	}
	ps->tbtt = false;
	ps->hps = false;
	clear_bit(B67_PS_POLL, &ps->flags);
	clear_bit(B67_PS_REVERT, &ps->flags);
	clear_bit(B67_PS_TBTT, &ps->flags);
	ps->nulls[0] = 0;
	ps->nulls[1] = 0;
	ps->polls = 0;
	ps->reverts = 0;
	ps->dozes = 0;
	spin_lock_bh(&ps->lock);
	clear_bit(B67_PS_BEACON, &ps->flags);
	clear_bit(B67_PS_CAB, &ps->flags);
	ps->dtim_period = 0;
	ps->ticks = 0;
	ps->ticks_late = 0;
	ps->sta_ticks = 0;
	ps->waits = 0;
	ps->unseen = 0;
	ps->cabs = 0;
	ps->cab_frames = 0;
	ps->cab_timeouts = 0;
	spin_unlock_bh(&ps->lock);
	b67_mgd_ps_apply(wl);
}

/* At the stop, with the mutex held and the work cancelled */
void b67_mgd_ps_stop(struct b67_wl *wl)
{
	struct b67_mgd_ps *ps = &wl->mgd.ps;

	ieee80211_purge_tx_queue(wl->hw, &ps->held);
	ps->tbtt = false;
	ps->hps = false;
	ps->flags = 0;
}

/*
 * mac80211's IEEE80211_CONF_PS: on, HPS is set, which the Null before it has
 * set already; off, HPS is cleared, as the frames that mac80211 sends then
 * have PM 0, without a Null at a frame to send (ieee80211_tx_h_dynamic_ps()).
 * The wake for a DTIM's group frames goes on through both, as the ticks and
 * the beacons have it: on in the middle of one, the doze waits for its end.
 */
void b67_mgd_ps_config(struct b67_wl *wl, bool on)
{
	struct b67_mgd *mgd = &wl->mgd;
	struct b67_mgd_ps *ps = &mgd->ps;

	mutex_lock(&wl->mutex);
	WRITE_ONCE(ps->conf, on);
	ps->hps = on;
	if (!on) {
		clear_bit(B67_PS_POLL, &ps->flags);
	} else if (!ps->tbtt && mgd->vif && mgd->on && wl->up && wl->tuned &&
		   !wl->ap.on) {
		/* After a beacon of the association (b67_mgd_tbtt()) */
		set_bit(B67_PS_TBTT, &ps->flags);
		/* The flag before the count; b67_mgd_rx(): the count first */
		smp_mb__after_atomic();
		if (READ_ONCE(mgd->beacons)) {
			clear_bit(B67_PS_TBTT, &ps->flags);
			b67_mgd_tbtt(wl);
		}
	}
	b67_mgd_ps_apply(wl);
	mutex_unlock(&wl->mutex);
}

/*
 * In mac80211's TX: its Nulls and PS-Polls to the station interface's AP wait
 * for the work. Whether the frame was taken.
 */
bool b67_mgd_ps_hold(struct b67_wl *wl, struct sk_buff *skb)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr = (const void *)skb->data;
	const struct ieee80211_vif *vif = READ_ONCE(wl->mgd.vif);

	if (!vif || info->control.vif != vif ||
	    info->flags & IEEE80211_TX_CTL_INJECTED ||
	    !(ieee80211_is_pspoll(hdr->frame_control) ||
	      ieee80211_is_any_nullfunc(hdr->frame_control)) ||
	    !ether_addr_equal(hdr->addr1, vif->bss_conf.bssid))
		return false;
	skb_queue_tail(&wl->mgd.ps.held, skb);
	ieee80211_queue_work(wl->hw, &wl->mgd.ps.work);
	return true;
}

/*
 * The frames held, in their order, each after HPS and WAKE: a Null's PM bit
 * is HPS, and a PS-Poll keeps WAKE up to the next beacon, on 0x21 as the
 * stock driver's (sta-mode.md 6.2 "Stock session 6d" [M]). First HPS is
 * cleared if a Null of PM 1 was not acknowledged and mac80211 has not set
 * IEEE80211_CONF_PS: the AP takes the station as awake, and mac80211 sends
 * another one; and SHM 0x12 is the AP's DTIM period of a beacon that came
 * after the TBTTs were written, unless a BSS has them now.
 */
void b67_mgd_ps_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl, mgd.ps.work);
	struct b67_mgd_ps *ps = &wl->mgd.ps;
	struct ieee80211_hdr *hdr;
	struct sk_buff *skb;

	mutex_lock(&wl->mutex);
	if (test_and_clear_bit(B67_PS_REVERT, &ps->flags) && ps->hps &&
	    !ps->conf) {
		ps->hps = false;
		ps->reverts++;
	}
	if (READ_ONCE(wl->mgd.beacons) &&
	    test_and_clear_bit(B67_PS_TBTT, &ps->flags) && ps->conf &&
	    !ps->tbtt && wl->mgd.vif && wl->mgd.on && wl->up && wl->tuned &&
	    !wl->ap.on)
		b67_mgd_tbtt(wl);
	if (test_and_clear_bit(B67_PS_PERIOD, &ps->flags) && ps->tbtt &&
	    wl->up && !wl->ap.on)
		b67_mgd_ps_period(wl);
	b67_mgd_ps_apply(wl);
	while ((skb = skb_dequeue(&ps->held))) {
		if (IEEE80211_SKB_CB(skb)->control.vif != wl->mgd.vif) {
			ieee80211_free_txskb(wl->hw, skb);
			continue;
		}
		hdr = (void *)skb->data;
		if (ieee80211_is_pspoll(hdr->frame_control)) {
			set_bit(B67_PS_POLL, &ps->flags);
			skb_set_queue_mapping(skb, IEEE80211_AC_BE);
			ps->polls++;
		} else {
			ps->hps = ieee80211_has_pm(hdr->frame_control);
			ps->nulls[ps->hps]++;
		}
		b67_mgd_ps_apply(wl);
		b67_tx_mgd(wl, skb);
	}
	mutex_unlock(&wl->mutex);
}

/* In the TX status delivery: a Null of PM 1 to the AP, not acknowledged */
void b67_mgd_ps_status(struct b67_wl *wl, struct sk_buff *skb)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr = (const void *)skb->data;
	const struct ieee80211_vif *vif = READ_ONCE(wl->mgd.vif);

	if (!vif || info->flags & IEEE80211_TX_STAT_ACK ||
	    !ieee80211_is_any_nullfunc(hdr->frame_control) ||
	    !ieee80211_has_pm(hdr->frame_control) ||
	    !ether_addr_equal(hdr->addr2, vif->addr) ||
	    !ether_addr_equal(hdr->addr1, vif->bss_conf.bssid))
		return;
	set_bit(B67_PS_REVERT, &wl->mgd.ps.flags);
	ieee80211_queue_work(wl->hw, &wl->mgd.ps.work);
}

/*
 * The wake for a DTIM's group frames. The AP sends them right after its DTIM
 * beacon, 0.5 ms after it in the station power save runs [M], before that
 * beacon reaches the host: so the wake begins at the tick of each TBTT that
 * may be a DTIM's, as ath9k's hardware wakes for a beacon at its TIM timer
 * and the host waits for it (PS_WAIT_FOR_BEACON). The beacon ends the wait,
 * or keeps it for its group frames if it is a DTIM with the group bit
 * (PS_WAIT_FOR_CAB), to the last one, which has no More Data. If the last is
 * not seen, the next beacon or tick ends it (ath9k: the next beacon), and the
 * tick also ends a wait whose beacon was not seen. The ticks and the AP's
 * beacons and group frames keep it whether IEEE80211_CONF_PS is on or not.
 */

/*
 * Whether TBTT N may be a DTIM's: by the DTIM count and period of the AP's
 * last beacon, or any before one is seen. With the lock held.
 */
static bool b67_mgd_ps_dtim(const struct b67_mgd_ps *ps, u32 n)
{
	return ps->dtim_period <= 1 ||
	       !((s32)(n - ps->dtim_tbtt) % ps->dtim_period);
}

/*
 * At the pre-TBTT interrupts (REASON) of the station interface's AP's TBTT,
 * in the control thread, while no BSS is on. At DTIM_TBTT, bit 19, the stock
 * driver's STA tick: SHM 0x30e, 0x320 and 0x322 zeroed, with no WAKE
 * (sta-mode.md 6.2 "Stock session 6b" and "Stock session 6f", Q-PS11 [M]).
 * That bit comes at the TBTT after a beacon of DTIM count 0: at each TBTT
 * with a DTIM period of 1, and with one above 1 at the TBTT after a DTIM's,
 * so it trails the DTIM and tells none to come. Then, at either bit, a wait
 * still open from an earlier TBTT ends, and one begins if this one may be a
 * DTIM's by the AP's TIM elements, unless its beacon has been seen already.
 * The TBTTs of the DTIMs themselves come with TBTT_INDI, bit 2, which the
 * stock driver masks: an AP has it at each TBTT without DTIM_TBTT (ap.md
 * 2.11 item 3 [M]); a STA's is set at its TBTTs too, as a status that
 * nothing services ("Stock session 6f", Q-PS11 [M]), and with both unmasked
 * and SHM 0x12 1 its host had one or the other at every TBTT [M]. Both may
 * come for one TBTT: it is ticked once. The pre-TBTT is 512 us (0x712, SHM
 * 0x96), so the TBTT is the one after, or one that is past (b67_ap_irq()).
 * Debugfs counts the DTIM_TBTT interrupts apart.
 */
void b67_mgd_ps_tick(struct b67_wl *wl, u32 reason)
{
	struct b67_mgd *mgd = &wl->mgd;
	struct b67_mgd_ps *ps = &mgd->ps;
	u32 us, pos, n;
	u64 tsf;

	mutex_lock(&wl->mutex);
	if (!mgd->vif || !mgd->on || !ps->tbtt || wl->ap.on || !wl->up)
		goto out;
	us = mgd->vif->bss_conf.beacon_int * 1024;
	if (!us)
		goto out;
	b67_tsf_read(wl, &tsf);
	n = div_u64_rem(tsf, us, &pos) + (pos >= us / 2);
	if (reason & B67_IRQ_DTIM_TBTT) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS, 0);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS2, 0);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_GROUP, 0);
	}
	spin_lock_bh(&ps->lock);
	if (reason & B67_IRQ_DTIM_TBTT)
		ps->sta_ticks++;
	if (ps->ticks && n == ps->tick_tbtt)
		goto unlock;
	ps->tick_tbtt = n;
	ps->ticks++;
	if (pos < us / 2)
		ps->ticks_late++;
	if (ps->dtim_period && ps->beacon_tbtt == n)
		goto unlock;
	if (test_and_clear_bit(B67_PS_BEACON, &ps->flags))
		ps->unseen++;
	if (test_and_clear_bit(B67_PS_CAB, &ps->flags))
		ps->cab_timeouts++;
	if (b67_mgd_ps_dtim(ps, n)) {
		set_bit(B67_PS_BEACON, &ps->flags);
		ps->waits++;
	}
unlock:
	spin_unlock_bh(&ps->lock);
	b67_mgd_ps_apply(wl);
out:
	mutex_unlock(&wl->mutex);
}

/*
 * The AP's beacon of TBTT N, with its TIM element: the DTIMs by its count and
 * period (mac80211 takes a period of 0 as 1); a period that changes, the
 * first one included, is for the work to write (b67_mgd_ps_period()). It ends
 * the wait of the last tick's TBTT, but one of an earlier TBTT that comes
 * late does not. With the lock held.
 */
static void b67_mgd_ps_beacon(struct b67_mgd_ps *ps, u32 n,
			      const struct ieee80211_tim_ie *tim)
{
	u8 period = max_t(u8, tim->dtim_period, 1);

	ps->beacon_tbtt = n;
	ps->dtim_tbtt = n + tim->dtim_count;
	if (period != ps->dtim_period)
		set_bit(B67_PS_PERIOD, &ps->flags);
	ps->dtim_period = period;
	if ((s32)(n - ps->tick_tbtt) >= 0)
		clear_bit(B67_PS_BEACON, &ps->flags);
	if (test_and_clear_bit(B67_PS_CAB, &ps->flags))
		ps->cab_timeouts++;
	if (!tim->dtim_count && tim->bitmap_ctrl & B67_TIM_CTL_GROUP) {
		set_bit(B67_PS_CAB, &ps->flags);
		ps->cabs++;
	}
}

/*
 * A group frame of the AP, data or action (as ath9k's): in a wait, the last
 * one ends it, also one whose beacon was not seen. With the lock held.
 */
static void b67_mgd_ps_group(struct b67_mgd_ps *ps, bool more)
{
	if (!(ps->flags & (BIT(B67_PS_BEACON) | BIT(B67_PS_CAB))))
		return;
	ps->cab_frames++;
	if (more)
		return;
	if (test_and_clear_bit(B67_PS_BEACON, &ps->flags))
		ps->unseen++;
	clear_bit(B67_PS_CAB, &ps->flags);
}

/*
 * In the RX poll, of a frame from the AP: at its beacon a PS-Poll's wake
 * ends; the beacon and the group frames go to the wait for the group frames.
 * The work writes WAKE, and SHM 0x12 at a new DTIM period, also out of power
 * save: the TBTTs stay written to the leave.
 */
static void b67_mgd_ps_rx(struct b67_wl *wl, const struct ieee80211_vif *vif,
			  const struct sk_buff *skb, unsigned int off)
{
	const struct ieee80211_hdr *hdr = (const void *)(skb->data + off);
	const struct ieee80211_mgmt *mgmt = (const void *)hdr;
	struct b67_mgd_ps *ps = &wl->mgd.ps;
	unsigned int ies = off + offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	u32 us = vif->bss_conf.beacon_int * 1024;
	unsigned long flags, was = READ_ONCE(ps->flags);
	__le16 fc = hdr->frame_control;
	const struct element *elem;
	u32 n;

	if (skb->len < off + sizeof(struct ieee80211_hdr_3addr) + FCS_LEN ||
	    !ether_addr_equal(hdr->addr2, vif->bss_conf.bssid))
		return;
	if (ieee80211_is_beacon(fc)) {
		if (skb->len < ies + FCS_LEN)
			return;
		clear_bit(B67_PS_POLL, &ps->flags);
		elem = cfg80211_find_elem(WLAN_EID_TIM, skb->data + ies,
					  skb->len - ies - FCS_LEN);
		if (elem && elem->datalen >= sizeof(struct ieee80211_tim_ie) &&
		    us) {
			n = div_u64(le64_to_cpu(mgmt->u.beacon.timestamp), us);
			spin_lock(&ps->lock);
			b67_mgd_ps_beacon(ps, n, (const void *)elem->data);
			spin_unlock(&ps->lock);
		}
	} else if (((ieee80211_is_data(fc) && ieee80211_has_fromds(fc)) ||
		    ieee80211_is_action(fc)) &&
		   is_multicast_ether_addr(hdr->addr1)) {
		spin_lock(&ps->lock);
		b67_mgd_ps_group(ps, ieee80211_has_moredata(fc));
		spin_unlock(&ps->lock);
	} else {
		return;
	}
	flags = READ_ONCE(ps->flags);
	if (flags != was &&
	    (READ_ONCE(ps->conf) || flags & BIT(B67_PS_PERIOD)))
		ieee80211_queue_work(wl->hw, &ps->work);
}

/*
 * HOSTF1 bit 2 (B67_HOSTF1_BSS) of the station interface, on from its add
 * through every association and leave: the stock driver as a STA has SHM
 * 0x5e = 0x0104 from its up, before the join (sta-mode.md 6.2 "Bit 19 as a
 * station" [M]). Without it, the microcode raises TBTT_INDI at each TBTT and
 * DTIM_TBTT at none, as for an AP without it (ap.md 3.1a [hw]). Off again at
 * the remove, as the up has it (b67_coreinit()), unless a BSS is on, whose
 * start has set it (b67_bss_begin()). With the mutex held.
 */
static void b67_mgd_hostf1(struct b67_wl *wl, bool on)
{
	u16 v;

	if (!wl->up)
		return;
	v = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1,
			on ? v | B67_HOSTF1_BSS : v & ~B67_HOSTF1_BSS);
}

/*
 * One at most. Alone the MAC is a STA's (bit 18 of maccontrol clear, ap.md
 * 3.2) and the TSF that of its BSS (sta-mode.md rows 4 and 5); with AP
 * interfaces only in AP+STA, whose combination has it. A station interface
 * alone needs no combination: mac80211 checks none for one interface.
 */
int b67_mgd_add(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	struct b67_mgd *mgd = &wl->mgd;
	const char *refusal;
	int err = -EBUSY;

	mutex_lock(&wl->mutex);
	if (mgd->vif || (wl->ap.first && !wl->apsta))
		goto out;
	refusal = wl->ap.first ? b67_apsta_refusal(wl, vif->addr) : NULL;
	if (refusal) {
		dev_err(&wl->core->dev, "no station interface %pM with the AP interfaces: %s\n",
			vif->addr, refusal);
		goto out;
	}
	if (wl->ap.first)
		dev_info(&wl->core->dev, "station interface %pM with the AP interfaces (AP+STA)\n",
			 vif->addr);
	/* Read without the mutex by the RX poll: see b67_mgd_rx() */
	WRITE_ONCE(mgd->vif, vif);
	WRITE_ONCE(mgd->on, false);
	mgd->beacons = 0;
	if (b67_modparam_ax_staps)
		b67_mgd_ps_reset(wl);
	/* The first BSS's mask stays (b67_op_set_bitrate_mask()) */
	if (!wl->ap.first)
		b67_mask_none(wl);
	if (wl->ap.on)
		b67_mgd_block(wl, vif->addr);
	else
		b67_mgd_write(wl, vif->addr, NULL);
	b67_mgd_hostf1(wl, true);
	b67_filter_update(wl);
	/* Its AP may have records from now on */
	b67_ap_jobs(wl);
	err = 0;
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * The words as at the end of an AP's BSS (b67_bss_end()), unless a BSS is on
 * (AP+STA), whose they are. SHM 0x308 stays, as the stock driver leaves it at
 * a BSS's stop (ap.md 2.7.1 item 9).
 */
void b67_mgd_remove(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	struct b67_mgd *mgd = &wl->mgd;
	bool suspended;

	mutex_lock(&wl->mutex);
	if (mgd->vif != vif)
		goto out;
	WRITE_ONCE(mgd->vif, NULL);
	WRITE_ONCE(mgd->on, false);
	if (b67_modparam_ax_staps) {
		ieee80211_purge_tx_queue(wl->hw, &mgd->ps.held);
		b67_mgd_ps_reset(wl);
	}
	if (wl->up && !wl->ap.on) {
		suspended = wl->tuned && !b67_mac_suspend(wl);
		b67_mgd_bssid(wl, NULL);
		b67_amt_write(wl, B67_AMT_SELF, wl->addr, B67_AMT_F_SELF);
		b67_write_addr(wl, B67_SHM_SH_MACADDR, wl->addr);
		b67_mgd_hostf1(wl, false);
		if (suspended) {
			b67_phy_ax_sta_color(wl, -1);
			b67_mac_resume(wl);
		}
	}
	b67_filter_update(wl);
	b67_sr_update(wl);
out:
	mutex_unlock(&wl->mutex);
}

/*
 * The PHY's colour of the station interface's AP (b67_mgd_changed()): its
 * own while associated, unless disabled, which leaves the one there is; none
 * after the leave
 */
static void b67_mgd_color(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	const struct ieee80211_bss_conf *conf = &vif->bss_conf;
	int color;

	if (vif->cfg.assoc && b67_own_color(conf))
		color = conf->he_bss_color.color;
	else if (!vif->cfg.assoc && wl->ax.sta_color_on)
		color = -1;
	else
		return;
	if (!wl->tuned || b67_mac_suspend(wl))
		return;
	b67_phy_ax_sta_color(wl, color);
	b67_mac_resume(wl);
}

/*
 * The TSF at a join, at its BSSID before the authentication, with no BSS on:
 * from 0 again under TBTTHOLD, as from the up. The stock driver writes the
 * TSF once per join, under TBTTHOLD with 0x188 and 0x18c, at its first beacon
 * (sta-mode.md 6.2 "Stock session 6b" item 7, 6d, Q-PS6 [M]). With HOSTF1 bit
 * 2 the microcode took the AP's TSF at the first beacon of every first join,
 * the AP's ahead of its own by seconds [hw], and took back stock's write 5.2
 * ms ahead (G16 [M]); after the AP's restart, 85 s behind, it took none, and
 * no beacon of the BSS reached the host for seconds, also out of power save
 * [hw] (STABIT19.md 5). Why is not in the spec; that it takes an AP's TSF
 * ahead of its own and not one far behind is inferred [I]. So the TSF is
 * written here, and the TBTTs after the first beacon of the association
 * (b67_mgd_tbtt()); a write at that beacon would never come.
 */
static void b67_mgd_tsf_restart(struct b67_wl *wl)
{
	b67_time_lock(wl);
	b67_tsf_write_locked(wl, 0);
	b67_time_unlock(wl);
}

/*
 * The BSSID, the association and what goes with it: the response rates of its
 * basic rates and, on 2.4 GHz, its slot time, as of an AP's BSS (ap.md 3.4
 * and 3.5 [M], as an AP; [std]). mac80211 gives the basic rates with the
 * BSSID, before the authentication, whose frames the STA acknowledges at
 * them: they are written then too, as b43 does in STA mode (public), and
 * again at the association. The colour goes into the AP's records
 * (sta-mode.md row 18 [I]). While a BSS is on (AP+STA), the words are its
 * and the records alone change: b67_mgd_alone() writes them at its stop.
 */
void b67_mgd_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed)
{
	struct b67_mgd *mgd = &wl->mgd;
	bool alone;

	mutex_lock(&wl->mutex);
	if (vif != mgd->vif || !wl->up)
		goto out;
	alone = !wl->ap.on;
	if (changed & BSS_CHANGED_BSSID && alone && !mgd->on && conf->bssid &&
	    !is_zero_ether_addr(conf->bssid))
		b67_mgd_tsf_restart(wl);
	if (changed & BSS_CHANGED_BSSID && alone)
		b67_mgd_write(wl, NULL, conf->bssid);
	if (changed & BSS_CHANGED_ASSOC && vif->cfg.assoc != mgd->on) {
		WRITE_ONCE(mgd->on, vif->cfg.assoc);
		/* The BSSID row of an associated station (b67_mgd_bssid()) */
		if (alone)
			b67_mgd_write(wl, NULL, conf->bssid);
		mgd->beacons = 0;
		if (b67_modparam_ax_staps)
			b67_mgd_ps_reset(wl);
		b67_filter_update(wl);
	}
	/*
	 * mac80211's power save allowed, as the stock driver's PM 1: the words
	 * that it zeroes then (sta-mode.md 6.2 "Stock session 6d" [M])
	 */
	if (b67_modparam_ax_staps && changed & BSS_CHANGED_PS && vif->cfg.ps) {
		b67_shm_write32(wl, B67_SHM_SHARED, B67_SHM_SH_PS_UNK_3B0, 0);
		b67_shm_write32(wl, B67_SHM_SHARED, B67_SHM_SH_PS_UNK_3B0 + 4,
				0);
		b67_shm_write32(wl, B67_SHM_SHARED, B67_SHM_SH_PS_UNK_3B0 + 8,
				0);
		b67_shm_write32(wl, B67_SHM_SHARED, B67_SHM_SH_PS_UNK_1BEC, 0);
	}
	if (changed & (BSS_CHANGED_ASSOC | BSS_CHANGED_BASIC_RATES |
		       BSS_CHANGED_ERP_SLOT) &&
	    alone && wl->tuned && !b67_mac_suspend(wl)) {
		b67_basic_rates_now(wl, conf->basic_rates);
		if (b67_band_2g(wl))
			b67_slot_time(wl, conf->use_short_slot);
		b67_mac_resume(wl);
	}
	/*
	 * The AP's colour, in the PHY's register of a station's and not in the
	 * own one, at the association, as stock's join wrote it (sta-mode.md
	 * 6.2 "Stock session 6b" and H1.1 [M]; b67_phy_ax_sta_color()), and at
	 * a change, before the AP's records have it, as stock's change of an
	 * AP's own wrote the PHY's before the rate record (H1.1 [M], as an
	 * AP). Stock wrote it at the join after the AP's peer slot and before
	 * the BSSID, which mac80211 gives earlier, before the authentication,
	 * when the colour is not known yet. A colour disabled leaves the one
	 * there is. At the leave, none. Here the PHY is written with the MAC
	 * suspended, as everywhere else.
	 */
	if (changed & (BSS_CHANGED_ASSOC | BSS_CHANGED_HE_BSS_COLOR) && alone)
		b67_mgd_color(wl, vif);
	if (changed & BSS_CHANGED_HE_BSS_COLOR && wl->tuned)
		b67_stas_color(wl, -1);
	/*
	 * Its AP's SR Parameter Set element, which mac80211 takes at the
	 * association without BSS_CHANGED_HE_OBSS_PD (mlme.c); that one only
	 * comes with an MLO link
	 */
	if (changed & (BSS_CHANGED_ASSOC | BSS_CHANGED_HE_OBSS_PD))
		b67_sr_update(wl);
	/* Its AP's ERP element, which mac80211 takes with the association too */
	if (changed & B67_ERP_CHANGED && wl->tuned)
		b67_stas_erp(wl);
out:
	mutex_unlock(&wl->mutex);
}

/*
 * A beacon of the BSS of the station interface, in the RX poll: the low 32
 * bits of its timestamp less the TSF of its RX header (dma.md 6.4, bits
 * 31:0 in us). The RX stamp is at a fixed time after the PPDU's start, not
 * before the end of L-SIG (sta-mode.md 6.1 row 15 [M] bounds; the point is
 * [U]); the timestamp is the AP's TSF at its own field, some 56 us into a
 * beacon at 6 Mbit/s (6.1 row 2 [I]). So the offset of a TSF that follows the
 * AP's is a few tens of us, and stays the same from one beacon to the next.
 * The microcode adopts the AP's TSF at the first beacon after a join: that
 * one's offset is the whole difference before it, and every later one's 33 to
 * 36 us, with no host write (row 5 [hw], S-2). The offsets are kept for what
 * needs the AP's TSF, and for debugfs; nothing is written. No mactime goes to
 * mac80211: the stamp has 32 bits, and the flag of its point would be
 * RX_FLAG_MACTIME_START (6.1 row 15).
 */
void b67_mgd_rx(struct b67_wl *wl, struct sk_buff *skb)
{
	const struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	const struct ieee80211_vif *vif = READ_ONCE(wl->mgd.vif);
	struct b67_mgd *mgd = &wl->mgd;
	const struct ieee80211_mgmt *mgmt;
	unsigned int off;
	u64 stamp;
	s32 offset;

	if (!vif || !READ_ONCE(mgd->on) ||
	    st->flag & RX_FLAG_FAILED_FCS_CRC)
		return;
	/* The radiotap fields of an HT, VHT or HE PPDU before it */
	off = b67_rtap_len(st);
	if (b67_modparam_ax_staps)
		b67_mgd_ps_rx(wl, vif, skb, off);
	if (skb->len < off + offsetof(struct ieee80211_mgmt, u.beacon.variable) +
		       FCS_LEN)
		return;
	mgmt = (const void *)(skb->data + off);
	if (!ieee80211_is_beacon(mgmt->frame_control) ||
	    !ether_addr_equal(mgmt->bssid, vif->bss_conf.bssid))
		return;
	stamp = le64_to_cpu(mgmt->u.beacon.timestamp);
	offset = (s32)(lower_32_bits(stamp) - st->device_timestamp);
	if (!mgd->beacons++) {
		mgd->offset_min = offset;
		mgd->offset_max = offset;
		/* The TBTTs that wait for it: b67_mgd_ps_config()'s barrier */
		smp_mb();
		if (b67_modparam_ax_staps &&
		    test_bit(B67_PS_TBTT, &mgd->ps.flags))
			ieee80211_queue_work(wl->hw, &mgd->ps.work);
	}
	mgd->offset = offset;
	mgd->offset_min = min(mgd->offset_min, offset);
	mgd->offset_max = max(mgd->offset_max, offset);
}

/*
 * Of the last beacon of a TBTT: the longest, as the order of the BSSes'
 * beacons is not known
 */
static u32 b67_last_beacon_us(struct b67_wl *wl)
{
	u16 len = wl->ap.first->beacon.len;
	const struct b67_bss *bss;
	unsigned int n;

	for (n = 0; (bss = b67_bss_next_beacons(&wl->ap, &n)); n++)
		if (bss->beacon.written)
			len = max(len, bss->beacon.len);
	return b67_beacon_us(wl, len);
}

/*
 * Whether the beacons of TBTT N are all sent: BEACON_TX_OK comes once for
 * each, as it starts (ap.md 2.11), so N has had as many passes with it as the
 * microcode has BSSes
 */
static bool b67_tpl_sent(const struct b67_ap *ap, u64 n)
{
	return ap->sent == n && ap->acks >= ap->bsses;
}

/*
 * Whether the templates may be written at TSF T, POS after TBTT N: once the
 * beacons of N are sent (b67_tpl_sent()) and the last has had its time on
 * air (ap->free). One may have waited for the medium a long time (12 ms seen
 * under load): until then they are left alone up to the middle of the
 * interval, as are those of passes that came together.
 */
static bool b67_tpl_free(const struct b67_wl *wl, u64 t, u64 n, u32 pos)
{
	const struct b67_ap *ap = &wl->ap;
	u32 interval = b67_beacon_int_us(ap);

	if (pos + B67_TPL_GUARD_BEFORE_US > interval)
		return false;
	if (b67_tpl_sent(ap, n))
		return t >= ap->free;
	return pos >= interval / 2;
}

/*
 * The TBTT whose beacon a template written POS after TBTT N goes out with:
 * the next, but N itself while its beacon may still wait for the medium (N's
 * beacons not all sent, before the middle), as the hardware reads the
 * template when it sends (b67_cntdwn_late())
 */
static u64 b67_tpl_tbtt(const struct b67_wl *wl, u64 n, u32 pos)
{
	const struct b67_ap *ap = &wl->ap;

	if (!b67_tpl_sent(ap, n) && pos < b67_beacon_int_us(ap) / 2)
		return n;
	return n + 1;
}

/*
 * Whether the count alone may be written where the templates are not free:
 * in the guard before TBTT N + 1, or after TBTT N before its first
 * BEACON_TX_OK; not from that on, while one of its beacons may be on air
 */
static bool b67_tpl_count(const struct b67_wl *wl, u64 n, u32 pos)
{
	const struct b67_ap *ap = &wl->ap;

	return pos + B67_TPL_GUARD_BEFORE_US > b67_beacon_int_us(ap) ||
	       ap->sent != n;
}

/* The countdown that mac80211 has for the BSS: of a switch, of a color change */
static enum b67_cntdwn b67_vif_cntdwn(const struct ieee80211_vif *vif)
{
	if (vif->bss_conf.csa_active)
		return B67_CNTDWN_CSA;
	if (vif->bss_conf.color_change_active)
		return B67_CNTDWN_COLOR;
	return B67_CNTDWN_NONE;
}

/*
 * In mac80211's channel switch (CSA) or BSS color change the count in a BSS's
 * template is one less at each TBTT: the stock driver writes the template of
 * each TBTT with its count, the microcode does not count (ap.md 2.9, 11). A
 * template has the count of the TBTT whose beacon it goes out with
 * (b67_tpl_tbtt()). The next count is written at the first pass of the
 * interrupt thread after BCNSUCCESS of the TBTT's beacons and their time on
 * air (one is set for then, b67_free_timer()), or else at the pre-TBTT
 * interrupt: with the whole template where the templates are free,
 * else alone (b67_cntdwn_late()), as under load where that interrupt comes in
 * the guard before the TBTT or after it. A template has one less for each
 * TBTT since the one before, so the count keeps to the TBTTs announced, down
 * to 1, below which mac80211 does not count (tx.c).
 * After the TBTT of the one of count 1 the switch or change is due: once
 * that TBTT's beacons are all sent (b67_tpl_sent()), or else at the next
 * update. A write that may have missed that beacon makes the end wait for the
 * TBTT after. mac80211 switches after the last BSS's; a change is of that BSS
 * alone, and mac80211 then gives its beacon and new color. The count does not
 * follow BCNSUCCESS: it comes once for each beacon, but its acks can be fewer
 * than the TBTTs (565 against 586 in 60 s, dma/interrupts.md), and one after
 * a late write is of the template before. A template's count is counted only
 * while mac80211 has its countdown: not after a color change ends, nor once a
 * switch aborts it (cfg.c), whose own count the next update writes. Returns
 * by how much less the count of the template of TBTT is due.
 */
static unsigned int b67_cntdwn(struct ieee80211_vif *vif,
			       enum b67_cntdwn *cntdwn, struct b67_beacon *b,
			       u64 tbtt)
{
	enum b67_cntdwn now = b67_vif_cntdwn(vif);

	if (*cntdwn != now)
		*cntdwn = B67_CNTDWN_NONE;
	if (!*cntdwn || b->tbtt >= tbtt)
		return 0;
	if (!ieee80211_beacon_cntdwn_is_complete(vif, 0))
		return tbtt - b->tbtt;
	if (b->first >= tbtt)
		return 0;
	*cntdwn = B67_CNTDWN_NONE;
	if (now == B67_CNTDWN_CSA) {
		ieee80211_csa_finish(vif, 0);
	} else {
		b->color_end = B67_COLOR_END_DUE;
		b->color = vif->bss_conf.color_change_color;
		ieee80211_color_change_finish(vif, 0);
	}
	return 0;
}

/* Returns the count after */
static u8 b67_cntdwn_step(struct ieee80211_vif *vif, unsigned int steps)
{
	u8 count = 0;

	while (steps-- && (count = ieee80211_beacon_update_cntdwn(vif, 0)) > 1)
		;
	return count;
}

/*
 * The count of TBTT TO alone, in the template of the BSS with that index, at
 * a pass POS after TBTT N where the templates are not free: in the guard, or
 * after the TBTT before its BEACON_TX_OK (b67_tpl_count()). Under load the
 * hardware reads the template when it sends the beacon, after contention,
 * not at the TBTT [I]: stock's template written 279 us after its TBTT, and
 * one that ended 23 us after it, still went out with their own beacons, 5.8
 * and 6.3 ms after the TBTT, with no count repeated (ap.md 2.10, Q43). Stock
 * rewrites the whole template whenever its handler runs, late too; here only
 * the words with mac80211's counts are written (struct b67_beacon), so a
 * beacon read meanwhile has the rest whole. The worst case is one beacon of a
 * switch whose CSA and ECSA counts are one apart, read between the writes of
 * their two words. The rest of an update waits for the templates to be free.
 * mac80211 is asked for its beacon again, as its end of the countdown reads
 * the count there (tx.c ieee80211_beacon_cntdwn_is_complete()). A
 * BEACON_TX_OK that has come in since the hard handler read the reasons (it
 * waits in the reason register while they are masked, dma/interrupts.md 6)
 * is of a beacon that may have had the count before: then the end waits for
 * the TBTT after. Returns whether written.
 */
static bool b67_cntdwn_late(struct b67_wl *wl, struct ieee80211_vif *vif,
			    u8 idx, struct b67_beacon *b, u64 n, u32 pos,
			    u64 to)
{
	u16 at, word = U16_MAX;
	unsigned int i;
	u8 count;

	if (!b67_tpl_count(wl, n, pos) || !b->cntdwn[0])
		return false;
	count = b67_cntdwn_step(vif, to - b->tbtt);
	dev_kfree_skb_any(ieee80211_beacon_get_template(wl->hw, vif, NULL, 0));
	for (i = 0; i < ARRAY_SIZE(b->cntdwn); i++)
		if (b->cntdwn[i])
			b->tpl[B67_TPL_HDR + b->cntdwn[i]] = count;
	for (i = 0; i < ARRAY_SIZE(b->cntdwn); i++) {
		at = ALIGN_DOWN(B67_TPL_HDR + b->cntdwn[i], sizeof(u32));
		if (!b->cntdwn[i] || at == word)
			continue;
		b67_tpl_write(wl, B67_TPL(idx) + at, b->tpl + at, sizeof(u32));
		word = at;
	}
	b->tbtt = to;
	b->first = to;
	if (b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) & B67_IRQ_BEACON_TX_OK)
		b->first++;
	return true;
}

/*
 * Whether the template of a BSS waits for a whole write for the announcement
 * of count 0 (b67_color_end()), at a pass whose template goes out with TBTT
 * TO (b67_tpl_tbtt()): the write with it once mac80211 has given its beacon
 * after (b67_color_given()); the write without it once the first beacon that
 * may have it is of a TBTT before TO, so sent, or left behind from the middle
 * of the interval where the TBTT is short of BEACON_TX_OK (merged). Each is at
 * the first pass where the templates are free, as a count's (one is set for
 * then, b67_free_timer()), not at the pre-TBTT interrupt alone, which can come
 * in the guard (FULL.md 7.72). So it is in one beacon of the BSS, as the
 * stock driver's.
 */
static bool b67_color_due(struct b67_beacon *b, u64 to)
{
	if (b->color_end == B67_COLOR_END_IN && b->first < to)
		b->color_end = B67_COLOR_END_OUT;
	return b->color_end == B67_COLOR_END_GIVEN ||
	       b->color_end == B67_COLOR_END_OUT;
}

/*
 * Beacon protection (ax_bcnprot): whether the template of a BSS is written
 * again for each TBTT, while it has a BIGTK, set (b67_ap_bigtk()) or with its
 * MME in the image (b67_beacon_mme()). mac80211 adds the MME with the next
 * IPN at each beacon it gives; a receiver drops a beacon whose IPN is not
 * above the last (802.11-2020 12.5.4); the microcode sends a template as
 * written: the stock driver's beacons kept theirs until the host wrote
 * another (mac/ciphers.md 9.5 [M]). So it is written as a countdown's: at
 * the first pass where the templates are free after the TBTT's beacons
 * (b67_free_timer()), else at the pre-TBTT interrupt, for the TBTT after. The
 * stock driver wrote a countdown's whole template for each TBTT, and its late
 * writes still went out with their beacon (ap.md 2.10 [M]). A write that is
 * put off (late) leaves a beacon with the IPN of the one before, which
 * protected receivers drop; a count written alone in it (b67_cntdwn_late())
 * is for the others. The IPN steps by more than one where mac80211 gives a
 * beacon in between. Bytes of the microcode's are in the MIC: the DTIM count,
 * which it writes for each TBTT (BCNPROT.md R6b [M]), so each image has the
 * count of its TBTT (b67_beacon_take()), or no MME (b67_beacon_dtim()); and
 * the group bit of a DTIM beacon with group frames, from SHM 0x322 (ap.md
 * 2.3, 13.2 [M on air]), which is that of mac80211's image
 * (HOST_BROADCAST_PS_BUFFERING, b67_bss_decide()).
 */
static bool b67_bcnprot(const struct b67_beacon *b)
{
	return b->prot || b->bigtk;
}

/*
 * Whether the template of a BSS is written again for each TBTT, in the timing
 * of b67_bcnprot()'s: protected, or with the profiles of its EMA set taking
 * turns (b67_beacon_ema()). That a template so written goes out at its TBTT
 * rests on beacon protection's router result [I: BCNPROT.md Router result 5b,
 * 2428 template updates for 2406 beacons, every MIC good]; the window of a
 * write before its TBTT is not known (ap.md 13.3 Q4 [U]).
 */
static bool b67_each_tbtt(const struct b67_beacon *b)
{
	return b67_bcnprot(b) || b67_ema_turns(b);
}

static void b67_group_arm(struct b67_ap *ap, u64 to);
static void b67_group_release(struct b67_wl *wl, bool late);

/*
 * EMA's turns, at the write of a transmitted BSS's image for TBTT TO, the
 * group frames of its nontransmitted BSSes as at a DTIM pass without EMA
 * (b67_ap_irq()), which leaves them to this: first (ARM false) the release of
 * a TBTT before that had no pass of its own, late; after the write (ARM) the
 * BSSes whose bits the image has are armed for its beacon (b67_group_arm()),
 * the DTIM of theirs (b67_beacon_get()). A set with nontransmitted BSSes is
 * one at most: three BSSes in all.
 */
static void b67_ema_groups(struct b67_wl *wl, u64 to, bool arm)
{
	struct b67_ap *ap = &wl->ap;

	if (!b67_nontx_on(ap))
		return;
	if (!arm && ap->group_tbtt < to)
		b67_group_release(wl, true);
	if (arm)
		b67_group_arm(ap, to);
}

/*
 * Whether a set's profiles take turns in its beacons, whose group frames
 * follow each write (b67_ema_groups())
 */
static bool b67_ema_rotates(const struct b67_ap *ap)
{
	const struct b67_bss *bss;
	unsigned int n;

	if (b67_ema_turns(&ap->first->beacon))
		return true;
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (b67_ema_turns(&bss->beacon))
			return true;
	return false;
}

/*
 * Of a BSS, at TSF T, POS after TBTT N: at a pre-TBTT interrupt (TBTT) the
 * update and the count, at another pass the count and the writes with and
 * without the announcement of count 0; at both the write of a protected
 * beacon. One of a BSS in addition to the first is written the first time
 * while it is not in use. After a move they wait for the new channel's.
 */
static void b67_bss_update(struct b67_wl *wl, struct b67_bss *bss,
			   u64 t, u64 n, u32 pos, bool tbtt)
{
	u64 to = b67_tpl_tbtt(wl, n, pos);
	enum b67_cntdwn cntdwn;
	unsigned int steps;
	bool end, prot;

	if (wl->ap.moved)
		return;
	steps = b67_cntdwn(bss->vif, &bss->cntdwn, &bss->beacon, to);
	end = b67_color_due(&bss->beacon, to);
	prot = b67_each_tbtt(&bss->beacon) && bss->beacon.tbtt < to;
	if (!steps && !end && !prot &&
	    (!tbtt || !test_bit(B67_AP_BEACON, &bss->dirty)))
		return;
	if (b67_beacon_kept(&bss->beacon, to)) {
		wl->ap.dtim_kept++;
		return;
	}
	if (bss->beacon.written && !b67_tpl_free(wl, t, n, pos)) {
		if (steps && b67_cntdwn_late(wl, bss->vif, bss->idx,
					     &bss->beacon, n, pos, to)) {
			bss->counts++;
			steps = 0;
		}
		if (tbtt && (steps || end || prot ||
			     test_bit(B67_AP_BEACON, &bss->dirty)))
			bss->late++;
		return;
	}
	b67_cntdwn_step(bss->vif, steps);
	if (b67_ema_turns(&bss->beacon))
		b67_ema_groups(wl, n + 1, false);
	/* Full order: a change that comes now is for the next update */
	test_and_clear_bit(B67_AP_BEACON, &bss->dirty);
	cntdwn = b67_vif_cntdwn(bss->vif);
	if (b67_beacon_get(wl, bss->vif, &bss->beacon,
			   b67_timbpos_others(&wl->ap, &bss->beacon), n + 1))
		return;
	b67_beacon_write(wl, bss->idx, &bss->beacon);
	b67_beacon_in(wl, &bss->beacon, n + 1);
	bss->updates++;
	bss->cntdwn = cntdwn;
	if (b67_ema_turns(&bss->beacon))
		b67_ema_groups(wl, n + 1, true);
}

/*
 * The number the microcode has, in both words as from the stock driver: the
 * first BSS and the others whose template is in. Which of the words it reads
 * is not known.
 */
static u16 b67_bsses(const struct b67_ap *ap)
{
	const struct b67_bss *bss;
	unsigned int n;
	u16 bsses = 1;

	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.written)
			bsses++;
	return bsses;
}

/*
 * HOST_BROADCAST_PS_BUFFERING, at a DTIM pass: of a BSS whose image in the
 * hardware is not a protected one of that DTIM (b67_beacon_pdtim()), whose
 * bit the microcode puts in from SHM 0x322, mac80211's DTIM count taken to 0
 * (b67_beacon_take()), so that its frames go on 0x24 now. Not in a
 * countdown, which ieee80211_beacon_get_tim() would count too: while
 * mac80211's count is another, they wait with mac80211.
 */
static void b67_bss_drain(struct b67_wl *wl, struct b67_bss *bss)
{
	struct ieee80211_mutable_offsets offs = { };

	dev_kfree_skb_any(b67_beacon_take(wl, bss->vif, &offs, 0, true, -1));
	bss->beacon.drained += b67_tx_buffered_bc(wl, bss->vif);
}

/*
 * HOST_BROADCAST_PS_BUFFERING: of a protected image of a DTIM
 * (b67_beacon_pdtim()), the one decision for its group frames, as one: the
 * frames that its group bit stands for went on 0x24 as it was taken
 * (b67_beacon_get()), those after it wait with mac80211; the bit, which its
 * MIC covers, is the one for SHM 0x322; with it, the ID of the last frame on
 * 0x24 is the cookie, written now (ap.md 2.6 [M]). Taken once for the image
 * (beacon.group_in), at its fetch (b67_groups_early()) or else at the DTIM
 * pass, never after the TBTT (b67_dtim_late()); the image stays to its TBTT
 * (b67_beacon_kept()). Ones on 0x24 with no bit in the image (suppressed and
 * posted again, b67_tx_to_group()) wait for a DTIM whose image has it: the
 * microcode held them so (BCNPROT.md Router result 3, U1 [I]). What it does
 * with the bit set and none on 0x24 is not known (BCNPROT.md 10, U2): both
 * are counted. Returns the BSS's bit for 0x322, or 0.
 */
static u16 b67_bss_decide(struct b67_wl *wl, struct b67_bss *bss)
{
	struct b67_beacon *b = &bss->beacon;
	bool waiting;
	u16 id;

	if (b->group_in)
		return b->group_bit ? BIT(bss->idx) : 0;
	b->group_in = true;
	b->group_bit = *b67_tim_ctl(b->tpl + B67_TPL_HDR, b->tim) &
		       B67_TIM_CTL_GROUP;
	waiting = b67_tx_group(wl->tx, bss->idx, &id);
	if (!b->group_bit) {
		b->group_wait += waiting;
		return 0;
	}
	if (!waiting) {
		b->group_none++;
		return BIT(bss->idx);
	}
	bss->groups++;
	b67_shm_write16(wl, B67_SHM_SHARED,
			B67_SHM_SH_MCASTCOOKIE(bss->idx), id);
	return BIT(bss->idx);
}

/*
 * Of one BSS at the DTIM of TBTT number TBTT: its bit for SHM 0x322, or 0.
 * The bits of its nontransmitted BSSes whose group frames the host holds
 * (b67_bss_hold()), for its TIM, if other than those of its template, make it
 * due for this TBTT (b67_tim_nontx()). The rest, the frames on 0x24, not at a
 * pass after the TBTT (LATE, b67_dtim_late()): with
 * HOST_BROADCAST_PS_BUFFERING, of a protected image of this DTIM, its own
 * decision (b67_bss_decide()); else the frames for after the DTIM that
 * mac80211 has go on 0x24 now (b67_bss_drain()), and the microcode's bit is
 * set for them.
 */
static u16 b67_bss_group(struct b67_wl *wl, struct b67_bss *bss, u64 tbtt,
			 bool late)
{
	u16 id, nontx = b67_nontx_held(wl, bss);

	/* With EMA's turns, of those in its image (b67_beacon_get()) */
	if (b67_ema_turns(&bss->beacon))
		nontx &= bss->beacon.profiles;
	bss->beacon.nontx = nontx;
	if (nontx != bss->beacon.nontx_in)
		b67_bss_beacon_dirty(bss);
	if (late)
		return 0;
	if (b67_ps_buffering(wl)) {
		if (b67_beacon_dtim_of(&bss->beacon, tbtt))
			return b67_bss_decide(wl, bss);
		b67_bss_drain(wl, bss);
	}
	if (!b67_tx_group(wl->tx, bss->idx, &id))
		return 0;
	bss->groups++;
	b67_shm_write16(wl, B67_SHM_SHARED,
			B67_SHM_SH_MCASTCOOKIE(bss->idx), id);
	return BIT(bss->idx);
}

/*
 * At the DTIM of TBTT number TBTT: the frame ID of the last group frame of
 * each BSS that has them on 0x24, and their bits for SHM 0x322. That the
 * microcode takes those of the BSSes in the order of the beacons is inferred.
 * With a nontransmitted BSS on, before the templates' writes, for the bits of
 * their TIMs (b67_ap_irq()). At a pass too late for the TBTT (LATE), only
 * those.
 */
static u16 b67_groups(struct b67_wl *wl, u64 tbtt, bool late)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;
	u16 bits;

	bits = b67_bss_group(wl, ap->first, tbtt, late);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.written)
			bits |= b67_bss_group(wl, bss, tbtt, late);
	return bits;
}

/*
 * Whether a DTIM pass at POS after TBTT LAST is too late for the DTIM of TBTT
 * AT to write SHM 0x322, or to take frames for it from mac80211: after the
 * TBTT, or in the guard before it. The microcode takes 0x322 for the next
 * beacon [I]; when it reads it is not known [U]. The stock driver writes it
 * at the DTIM_TBTT interrupt, 5 ms before the TBTT (ap.md 2.5 [M]); a write
 * 129 us after the TBTT was taken for the beacon after, of DTIM count 1: its
 * group bit set there and 0x24 released after it, the DTIM beacon before sent
 * with the bit of its image cleared (BCNPROT.md Router result 3 [I]). So the
 * bit on air is the microcode's, set or clear (U3 [I]). Here a write waits
 * for the next DTIM, as do the frames; the margin is the templates' guard,
 * the time a beacon may be due before its TBTT.
 */
static bool b67_dtim_late(const struct b67_ap *ap, u64 last, u32 pos, u64 at)
{
	return at == last ||
	       pos + B67_TPL_GUARD_BEFORE_US > b67_beacon_int_us(ap);
}

/*
 * Whether no group frames of any BSS are on 0x24: none of the release of a
 * DTIM before, whose statuses come up to 22 ms after its TBTT (ap.md 2.6
 * [M]), which a cookie or a 0x322 written meanwhile could change; the stock
 * driver writes them 5 ms before the TBTT, long after.
 */
static bool b67_groups_quiet(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;
	u16 id;

	if (b67_tx_group(wl->tx, ap->first->idx, &id))
		return false;
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.written && b67_tx_group(wl->tx, bss->idx, &id))
			return false;
	return true;
}

/*
 * At a DTIM pass too late for TBTT AT (b67_dtim_late()): one more, and the
 * protected images of that DTIM with the group bit whose decision was not
 * taken at their fetch. Their beacons go out with 0x322's bit 0, so with the
 * bit cleared, which their MIC covers (U3 [I]); their frames wait on 0x24.
 */
static bool b67_bss_missed(struct b67_bss *bss, u64 at)
{
	struct b67_beacon *b = &bss->beacon;

	return b67_beacon_dtim_of(b, at) && !b->group_in &&
	       *b67_tim_ctl(b->tpl + B67_TPL_HDR, b->tim) & B67_TIM_CTL_GROUP;
}

static void b67_groups_missed(struct b67_wl *wl, u64 at)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;

	ap->dtim_late++;
	ap->group_missed += b67_bss_missed(ap->first, at);
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (bss->beacon.written)
			ap->group_missed += b67_bss_missed(bss, at);
}

/* Of one BSS: whether its decision is taken now; its bit in BITS */
static bool b67_bss_early(struct b67_wl *wl, struct b67_bss *bss, u64 tbtt,
			  u16 *bits)
{
	bool due;

	if (!b67_beacon_dtim_of(&bss->beacon, tbtt))
		return false;
	due = !bss->beacon.group_in;
	*bits |= b67_bss_decide(wl, bss);
	return due;
}

/*
 * HOST_BROADCAST_PS_BUFFERING, at a pass of the control thread after TBTT N
 * other than the pre-TBTT interrupt, whose own decisions follow at once, a
 * DTIM's N + 1 on time (b67_dtim_late()), with N's beacons all sent
 * (b67_tpl_sent()), whose updates have taken the protected images of N + 1
 * (QUIET: of b67_groups_quiet() before them): the decisions of those images
 * (b67_bss_decide()), and SHM 0x322 with their bits, now, at their fetch, an
 * interval before the TBTT, which the microcode takes for N + 1, the next
 * beacon (b67_dtim_late()). Else at the DTIM pass, if on time: where one of
 * N's beacons may take 0x322 still, or a release is on 0x24. The bits of the
 * other BSSes are written there.
 */
static void b67_groups_early(struct b67_wl *wl, u64 n, bool quiet)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int i;
	u16 bits = 0;
	bool due;

	if (!quiet)
		return;
	due = b67_bss_early(wl, ap->first, n + 1, &bits);
	for (i = 0; (bss = b67_bss_next_beacons(ap, &i)); i++)
		if (bss->beacon.written &&
		    b67_bss_early(wl, bss, n + 1, &bits))
			due = true;
	if (!due)
		return;
	ap->group_early++;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_GROUP, bits);
}

/*
 * At a pass with BEACON_TX_OK, POS after TBTT LAST: one more of the TBTT's
 * beacons, and its time from the TBTT, what it waited for the medium and the
 * thread's latency. A TBTT left with fewer passes than beacons (merged) had
 * two BEACON_TX_OK in one pass, or a beacon that was not sent.
 */
static void b67_beacon_sent(struct b67_ap *ap, u64 last, u32 pos)
{
	u32 interval = b67_beacon_int_us(ap);

	if (ap->sent != last) {
		if (ap->sent != U64_MAX && ap->acks < ap->bsses)
			ap->merged++;
		ap->sent = last;
		ap->acks = 0;
	}
	ap->acks++;
	ap->beacons++;
	ap->sent_pos = pos < interval / 2 ? pos : (int)pos - (int)interval;
	ap->sent_pos_min = min(ap->sent_pos_min, ap->sent_pos);
	ap->sent_pos_max = max(ap->sent_pos_max, ap->sent_pos);
}

/*
 * Whether the template of a BSS waits for the templates to be free: with the
 * count of a countdown, or for the announcement of count 0 from mac80211's
 * beacon after until the write without it (b67_color_due()), or written for
 * each TBTT (b67_each_tbtt())
 */
static bool b67_waits(enum b67_cntdwn cntdwn, const struct b67_beacon *b)
{
	return cntdwn || b->color_end == B67_COLOR_END_GIVEN ||
	       b->color_end == B67_COLOR_END_IN ||
	       b->color_end == B67_COLOR_END_OUT || b67_each_tbtt(b);
}

/* Of all BSSes */
static bool b67_due(const struct b67_ap *ap)
{
	const struct b67_bss *bss;
	unsigned int n;

	if (b67_waits(ap->first->cntdwn, &ap->first->beacon))
		return true;
	for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
		if (b67_waits(bss->cntdwn, &bss->beacon))
			return true;
	return false;
}

/*
 * A color change's count 1 in the template of the BSS of VIF, which B has, at
 * a pass where the templates are free, after its writes: whether its
 * stations' records take the new color now. The stock driver's handler of the
 * template of count 1 wrote their link and rate copies with it, and the PHY's,
 * once that template was in; its beacons of the counts before had the old
 * one, disabled (ap.md 2.10 Q43, sta-mode.md 6.2 H1.1 [M]). Here the template
 * of count 1 is written at the first free pass after the beacons of count 2
 * (b67_beacon_update()), most of an interval before the stock driver's, which
 * was at the pre-TBTT interrupt of count 1; or its count alone, late
 * (b67_cntdwn_late()), and then they take it at the next free pass. Without a
 * channel, or with no offset of the count, they take it at mac80211's end of
 * the change, which otherwise has their color (b67_color_other()).
 */
static bool b67_color_one(const struct ieee80211_vif *vif,
			  struct b67_beacon *b)
{
	const struct ieee80211_bss_conf *conf = &vif->bss_conf;

	if (!conf->color_change_active || !b->cntdwn[0] ||
	    b->tpl[B67_TPL_HDR + b->cntdwn[0]] > 1 ||
	    b->rec_color == conf->color_change_color)
		return false;
	b->rec_color = conf->color_change_color;
	b->rec_new = true;
	return true;
}

/*
 * Of all BSSes, as b67_bss_update(), and the decisions of a DTIM's group
 * frames at their images' fetch (b67_groups_early()); then, where the
 * templates are free,
 * the new color of a change at its count 1 (b67_color_one()): the stations'
 * records, and the PHY's with the first BSS's (b67_ap_color())
 */
static void b67_updates(struct b67_wl *wl, u64 t, u64 n, u32 pos, bool tbtt)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *first = ap->first, *bss;
	bool one, early, quiet = false;
	unsigned int i;
	int color = -1;

	early = !tbtt && b67_ps_buffering(wl) &&
		!b67_dtim_count(n + 1, ap->dtim_period) &&
		b67_tpl_sent(ap, n) && !b67_dtim_late(ap, n, pos, n + 1);
	if (early)
		quiet = b67_groups_quiet(wl);
	b67_bss_update(wl, first, t, n, pos, tbtt);
	for (i = 0; (bss = b67_bss_next_beacons(ap, &i)); i++)
		b67_bss_update(wl, bss, t, n, pos, tbtt);
	if (early)
		b67_groups_early(wl, n, quiet);
	if (!b67_tpl_free(wl, t, n, pos))
		return;
	WRITE_ONCE(ap->due, false);
	if (!wl->tuned)
		return;
	one = b67_color_one(first->vif, &first->beacon);
	if (one && first->vif->bss_conf.he_support)
		color = b67_ap_color(wl, first->beacon.rec_color);
	for (i = 0; (bss = b67_bss_next_beacons(ap, &i)); i++)
		if (b67_color_one(bss->vif, &bss->beacon))
			one = true;
	if (one)
		b67_stas_color(wl, color);
}

/*
 * While a write waits (due), at TSF T: a pass of the control thread when the
 * templates are free (ap->free), from the general-purpose timer (its unit us,
 * dma/interrupts.md, inferred), whose interrupt the hard handler stops. So
 * the next count is written about an interval before its TBTT, after the
 * beacons' BEACON_TX_OK, as the AX drivers that count on the host do in their
 * beacon-sent handling (ath11k/ath12k for a color change, iwlwifi mvm for a
 * switch). Not at BEACON_TX_OK itself: it comes as a beacon starts, and the
 * beacons of the other BSSes follow it, one each (ap.md 2.11). Set at each,
 * for the middle of the interval until the last. The thread's other passes
 * stay, for a timer whose pass does not come in time: one could come
 * milliseconds late (FULL.md 7.63).
 */
static void b67_free_timer(struct b67_wl *wl, u64 t)
{
	u64 free = wl->ap.free;

	b67_irq_set(wl, B67_IRQ_TIMEOUT, true);
	b67_write32(wl, B67_MMIO_GPTIMER, free > t ? free - t : 1);
}

/*
 * At a DTIM pass with a nontransmitted BSS on, after the templates' writes,
 * or with EMA's turns after the write of the image (b67_ema_groups()):
 * the nontransmitted BSSes whose group frames, held by the host, go after the
 * DTIM beacon of TBTT TO, which the templates in the hardware now go out with
 * (b67_tpl_tbtt()). Those whose bit is in the TIM of their transmitted BSS's
 * template: b67_tim_nontx() comes after every failure of b67_beacon_get(),
 * and a write follows each image, so beacon.nontx_in is what the hardware
 * has. Frames that come after the bits are written go with them: the
 * stations are awake up to the last one, which has no More Data.
 */
static void b67_group_arm(struct b67_ap *ap, u64 to)
{
	struct b67_bss *bss;
	unsigned int n;
	bool armed = false;

	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++) {
		if (!bss->tx)
			continue;
		bss->group_armed = bss->tx->beacon.nontx_in &
				   BIT(bss->bssid_index);
		armed |= bss->group_armed;
	}
	ap->group_tbtt = armed ? to : U64_MAX;
}

/*
 * The group frames of the armed nontransmitted BSSes (b67_group_arm()), posted
 * by the host once the DTIM beacon of ap->group_tbtt is on air: at the pass
 * with the BEACON_TX_OK of the last beacon of that TBTT (b67_tpl_sent()).
 * - BEACON_TX_OK comes once per beacon (ap.md 2.11 item 1 [M]), no later than
 *   the beacon's start on air (2.11 item 2 [M]). The host's ack of it came
 *   after that start: under load 42 us before the timestamp field at the
 *   earliest (2.11 item 2 [M]), a field that starts 54.7 us into a beacon at
 *   6 Mbit/s [std]; at 2.4 GHz 377 us before it (median of 514 paired,
 *   deferred beacons too), 384 us into the frame (8 item 1, K4 [M]). The stock
 *   driver's handler of it only acks it (2.11 item 2 [M]).
 * - This pass comes after the ack, so the frames find the beacon on air and
 *   go after it. Which of a TBTT's beacons is the transmitted BSS's is not
 *   known, as the order of the BSSes' beacons is not: after the last one it is
 *   out.
 * - LATE: at a later pass, of a TBTT whose last BEACON_TX_OK had no pass of its
 *   own (two in one pass, or a beacon not sent). Its beacons leave up to 10 ms
 *   after the TBTT (2.10 [M]), long before.
 * The bit stays in the image up to the next DTIM pass, which writes it again
 * for frames that come in the meantime; an image of before, of a countdown,
 * has it no longer. With a DTIM period above 1 (the transmitted BSS's; the
 * profiles' is 1, b67_nontx_refusal()) the beacons before the next DTIM would
 * have it with no frames after them: out at the next TBTT's write. With EMA's
 * turns (b67_ema_refusal()) each beacon with a profile is a DTIM of its BSS.
 */
static void b67_group_release(struct b67_wl *wl, bool late)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	unsigned int n;

	ap->group_tbtt = U64_MAX;
	if (late)
		ap->group_late++;
	for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++) {
		if (!bss->tx || !bss->group_armed)
			continue;
		bss->group_armed = false;
		bss->groups++;
		bss->group_frames += b67_tx_group_release(wl->tx, bss->idx,
							  wl->chanspec);
		bss->tx->beacon.nontx &= ~BIT(bss->bssid_index);
		if (ap->dtim_period > 1)
			b67_bss_beacon_dirty(bss->tx);
	}
}

/*
 * In the control thread: at the AP's interrupts, and at its other passes
 * while a write waits for the templates to be free (due). The time it waited
 * for the mutex, in ns, or 0.
 */
u64 b67_ap_irq(struct b67_wl *wl, u32 reason)
{
	bool dtim = reason & B67_IRQ_DTIM_TBTT;
	bool tbtt = dtim || reason & B67_IRQ_TBTT_INDI;
	struct b67_ap *ap = &wl->ap;
	struct b67_bss *bss;
	u64 tsf, last, unsent, at, to = 0, wait = 0;
	u16 groups = 0;
	unsigned int n;
	bool sent, nontx, late = false;
	u32 pos;

	if (!mutex_trylock(&wl->mutex)) {
		wait = ktime_get_mono_fast_ns();
		mutex_lock(&wl->mutex);
		wait = max_t(u64, ktime_get_mono_fast_ns() - wait, 1);
	}
	if (!ap->on)
		goto out;
	if (!tbtt && !(reason & B67_IRQ_BEACON_TX_OK) && !ap->due)
		goto out;

	b67_tsf_read(wl, &tsf);
	last = div_u64_rem(tsf, b67_beacon_int_us(ap), &pos);
	if (reason & B67_IRQ_BEACON_TX_OK) {
		b67_beacon_sent(ap, last, pos);
		sent = b67_tpl_sent(ap, last);
		if (ap->group_tbtt < last ||
		    (ap->group_tbtt == last && sent))
			b67_group_release(wl, ap->group_tbtt < last);
		/*
		 * Free from the middle, as with no BEACON_TX_OK, until the one
		 * of the last beacon: then after its time on air. A pass late
		 * in the interval, as one with the pre-TBTT interrupt, has the
		 * BEACON_TX_OK of a beacon that started long before: free from
		 * the middle at the latest.
		 */
		ap->free = tsf - pos + b67_beacon_int_us(ap) / 2;
		if (sent)
			ap->free = min_t(u64, ap->free,
					 tsf + b67_last_beacon_us(wl) +
					 B67_TPL_GUARD_AFTER_US);
		/* The beacons of the TBTTs before it are all sent */
		unsent = last + sent;
		bss = ap->first;
		b67_cntdwn(bss->vif, &bss->cntdwn, &bss->beacon, unsent);
		for (n = 0; (bss = b67_bss_next_beacons(ap, &n)); n++)
			b67_cntdwn(bss->vif, &bss->cntdwn, &bss->beacon,
				   unsent);
		WRITE_ONCE(ap->due, b67_due(ap));
		if (ap->due)
			b67_free_timer(wl, tsf);
	} else if (!tbtt) {
		if (b67_tpl_free(wl, tsf, last, pos) ||
		    b67_tpl_count(wl, last, pos))
			b67_updates(wl, tsf, last, pos, false);
		else if (reason & B67_IRQ_TIMEOUT)
			/* Before the time: the TBTT's beacons may not be sent */
			b67_free_timer(wl, tsf);
		goto out;
	}
	if (!tbtt)
		goto out;

	/* Of the TBTT after, but one that is past (b67_dtim_count()) */
	at = last + (pos >= b67_beacon_int_us(ap) / 2);
	if (ap->dtim_period > 1 &&
	    dtim != !b67_dtim_count(at, ap->dtim_period))
		ap->dtim_off++;
	if (dtim) {
		ap->dtim_tbtt++;
		ap->dtim_pos = pos;
		ap->dtim_pos_min = min(ap->dtim_pos_min, pos);
		ap->dtim_pos_max = max(ap->dtim_pos_max, pos);
		late = b67_dtim_late(ap, last, pos, at);
		if (late)
			b67_groups_missed(wl, at);
	} else {
		ap->tbtt++;
	}
	/*
	 * With a nontransmitted BSS, the group frames first, so that the bits
	 * of the templates written now are of the frames that the host holds,
	 * after the release of those of a DTIM beacon that is out (late).
	 * Stock writes the words before 0x30e/0x320 and 0x322 after them
	 * (ap.md 2.7.1 q6 [M]); where its template writes fall in that order
	 * is not known. With EMA's turns the arming follows each write instead
	 * (b67_ema_groups()): an image put off is of the turn before.
	 */
	nontx = dtim && b67_nontx_on(ap);
	if (nontx) {
		to = b67_tpl_tbtt(wl, last, pos);
		if (ap->group_tbtt < to)
			b67_group_release(wl, true);
		groups = b67_groups(wl, at, late);
	}
	b67_updates(wl, tsf, last, pos, true);
	if (dtim && !nontx)
		groups = b67_groups(wl, at, late);
	if (nontx && !b67_ema_rotates(ap))
		b67_group_arm(ap, to);
	ap->bsses = b67_bsses(ap);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS, ap->bsses);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_N_BSS2, ap->bsses);
	if (dtim && !late)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_GROUP,
				groups);
out:
	mutex_unlock(&wl->mutex);
	return wait;
}

static void b67_dump_shm(struct b67_wl *wl, struct seq_file *s,
			 const char *name, u16 offset, unsigned int n)
{
	unsigned int i;

	seq_printf(s, "SHM 0x%03x %s:", offset, name);
	for (i = 0; i < n; i++)
		seq_printf(s, " %04x",
			   b67_shm_read16(wl, B67_SHM_SHARED,
					  offset + 2 * i));
	seq_putc(s, '\n');
}

static void b67_dump_amt(struct b67_wl *wl, struct seq_file *s,
			 unsigned int index)
{
	seq_printf(s, "AMT 0x%02x: %08x %08x\n", index,
		   b67_shm_read32(wl, B67_SHM_RCMTA, 2 * index),
		   b67_shm_read32(wl, B67_SHM_RCMTA, 2 * index + 1));
}

static void b67_dump_tpl(struct b67_wl *wl, struct seq_file *s,
			 u16 offset, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i += sizeof(u32)) {
		if (i % 32 == 0)
			seq_printf(s, "%stemplate RAM 0x%04x:", i ? "\n" : "",
				   offset + i);
		b67_write32(wl, B67_MMIO_RAM_CONTROL, offset + i);
		seq_printf(s, " %08x", b67_read32(wl, B67_MMIO_RAM_DATA));
	}
	seq_putc(s, '\n');
}

/*
 * debugfs bss_color: on or off, the own colour, the station interface's AP's
 * if in force, and the PHY's words if it can
 */
void b67_color_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_phy_ax *ax = &wl->ax;
	bool phy;

	mutex_lock(&wl->mutex);
	phy = wl->up && wl->tuned && !b67_mac_suspend(wl);
	seq_printf(s, "%s, own colour %u, reset colour %u: ",
		   ax->color_off ? "off" : "on", ax->color,
		   B67_PHY_AX_BSS_COLOR_RESET);
	if (phy)
		seq_printf(s, "PHY 0x%04x 0x%04x\n", B67_PHY_AX_BSS_COLOR,
			   b67_phy_read(wl, B67_PHY_AX_BSS_COLOR));
	else
		seq_puts(s, "PHY not read\n");
	if (ax->sta_color_on)
		seq_printf(s, "AP's colour %u", ax->sta_color);
	else
		seq_puts(s, "no AP's colour");
	seq_printf(s, ", reset colour %u: ", B67_PHY_AX_STA_COLOR_RESET);
	if (phy) {
		seq_printf(s, "PHY 0x%04x 0x%04x 0x%04x 0x%04x\n",
			   B67_PHY_AX_STA_COLOR,
			   b67_phy_read(wl, B67_PHY_AX_STA_COLOR),
			   B67_PHY_AX_COLOR_CTL,
			   b67_phy_read(wl, B67_PHY_AX_COLOR_CTL));
		b67_mac_resume(wl);
	} else {
		seq_puts(s, "PHY not read\n");
	}
	mutex_unlock(&wl->mutex);
}

/*
 * Off, the PHY has the resets' colours, on the own one and the station
 * interface's AP's: now if the core is up and on its channel, else from the
 * next calibration of a chanspec, or the next association
 */
int b67_color_switch(struct b67_wl *wl, bool on)
{
	int err = 0;

	mutex_lock(&wl->mutex);
	wl->ax.color_off = !on;
	if (wl->up && wl->tuned) {
		err = b67_mac_suspend(wl);
		if (!err) {
			b67_phy_ax_bss_color_write(wl);
			b67_mac_resume(wl);
		}
	}
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * Spatial reuse (OBSS-PD), with ax_sr (sr-twt.md 2 and 4). The microcode
 * applies it itself [I] from shared memory: a block of thresholds and TX
 * power references at 0x3e4-0x3f0, which stock writes at every up with the
 * values below (2.2), two counters, an options word, and bit 1 of host flags
 * 2 (2.3). The thresholds are signed 16-bit dBm. Of the block, 0x3e6, 0x3e8
 * and 0x3ea are proven by writes (2.2, 2.8, 2.10); the others are inferred by
 * value and order (2.2 [I]). The SRG's two bitmaps alone are in PHY registers
 * (2.10 [M]); no other PHY, radio, table, PSM-X or D11 register write goes
 * with SR (2.4 [M]). Whether the microcode or the PHY tells an SRG PPDU by
 * them is not known [U]. Both cores run the same microcode, whose SHM it is;
 * only the 5 GHz core's was traced (Q-SR6).
 */
#define B67_SHM_SH_SR_NSRG_PDMIN	0x03E4
#define B67_SHM_SH_SR_NSRG_PDMAX	0x03E6
#define B67_SHM_SH_SR_SRG_PDMIN		0x03E8
#define B67_SHM_SH_SR_SRG_PDMAX		0x03EA
#define B67_SHM_SH_SR_TXPWRREF		0x03EC
/* The non-SRG and SRG txpwrref0, in an order that is not known */
#define B67_SHM_SH_SR_TXPWRREF0		0x03EE
#define B67_SHM_SH_SR_TXPWRREF0_2	0x03F0
#define B67_SHM_SH_SR_OPP_CNT		0x03F2	/* sr_opp_cnt */
#define B67_SHM_SH_SR_TX_CNT		0x03F4	/* sr_tx_cnt */
#define B67_SHM_SH_SR_OPTIONS		0x03F6
#define  B67_SR_OPTIONS_HE		0x0005	/* sr_config options 1 */
#define  B67_SR_OPTIONS_HE_VHT		0x0007	/* options 2: bit 1 VHT [I] */
#define  B67_SR_OPTIONS_SEEN		0x0007	/* Bits 0 and 2 are [U] */
#define B67_HOSTF2_SR			0x0002	/* Set by options 1 */

/* The block at stock's up, in dBm; -82 and -62 are 802.11's OBSS_PD min and non-SRG max [std] */
#define B67_SR_PD_MIN			(-82)
#define B67_SR_PD_MAX			(-62)
#define B67_SR_TXPWRREF			25
#define B67_SR_TXPWRREF0		5

static unsigned int modparam_ax_sr;
module_param_named(ax_sr, modparam_ax_sr, uint, 0644);
MODULE_PARM_DESC(ax_sr,
		 "802.11ax: spatial reuse (OBSS-PD) as mac80211's interfaces ask it, from its next change: 0 off (default), 1 on HE PPDUs, 2 on HE and VHT PPDUs");

/* What the interfaces ask, merged */
struct b67_sr_want {
	bool on;
	int nsrg_max;			/* dBm */
	u16 options;
	struct b67_sr_srg srg;
};

/* No SRG: its thresholds as at the up (sr-twt.md 2.2), no BSS in it */
static const struct b67_sr_srg b67_sr_srg_none = {
	.min = B67_SR_PD_MIN,
	.max = B67_SR_PD_MAX,
};

/*
 * The non-SRG OBSS-PD max of mac80211's settings, as mt7915's: -82 dBm plus
 * the Non-SRG OBSS PD Max Offset where it is present, -82 if non-SRG OBSS-PD
 * SR is disallowed, else -62, stock's default (sr-twt.md 4 [I]); at most -62
 * [std].
 */
static int b67_sr_nsrg_max(const struct ieee80211_he_obss_pd *pd)
{
	if (pd->sr_ctrl & IEEE80211_HE_SPR_NON_SRG_OBSS_PD_SR_DISALLOWED)
		return B67_SR_PD_MIN;
	if (pd->sr_ctrl & IEEE80211_HE_SPR_NON_SRG_OFFSET_PRESENT)
		return min(B67_SR_PD_MIN + pd->non_srg_max_offset,
			   B67_SR_PD_MAX);
	return B67_SR_PD_MAX;
}

/*
 * The SRG of mac80211's settings, where SRG Information is present: its
 * OBSS-PD min and max, -82 dBm plus their offsets, the max at most -62 dBm
 * (nl80211 takes offsets of 0 to 20) and the min at most the max [std]; its
 * BSS colour and partial BSSID bitmaps, octet 0 with bits 0-7 [std], whole, as
 * mt7915's (mt7915_mcu_set_obss_spr_bitmap()) [I]
 */
static void b67_sr_srg_of(struct b67_sr_srg *srg,
			  const struct ieee80211_he_obss_pd *pd)
{
	int max;

	if (!(pd->sr_ctrl & IEEE80211_HE_SPR_SRG_INFORMATION_PRESENT)) {
		*srg = b67_sr_srg_none;
		return;
	}
	max = min(B67_SR_PD_MIN + pd->max_offset, B67_SR_PD_MAX);
	*srg = (struct b67_sr_srg) {
		.on = true,
		.min = min(B67_SR_PD_MIN + pd->min_offset, max),
		.max = max,
		.colors = get_unaligned_le64(pd->bss_color_bitmap),
		.bssids = get_unaligned_le64(pd->partial_bssid_bitmap),
	};
}

static bool b67_sr_srg_same(const struct b67_sr_srg *a,
			    const struct b67_sr_srg *b)
{
	return a->on == b->on && a->min == b->min && a->max == b->max &&
	       a->colors == b->colors && a->bssids == b->bssids;
}

/*
 * An interface's settings into the merge: SR if each interface asks it, at
 * the lowest of their thresholds; an SRG if each has one, at the lowest of
 * its thresholds, of the BSSes in all of their bitmaps. The radio has one set
 * of words for all its BSSes (sr-twt.md 2.2, 2.10), so it takes what every one
 * of them allows (policy). mac80211 gives an AP's from hostapd's he_spr_*
 * options, a station's from its AP's SR Parameter Set element at the
 * association; an interface that is not HE asks none.
 */
static void b67_sr_take(struct b67_sr *sr, struct b67_sr_want *w,
			const struct ieee80211_bss_conf *conf)
{
	const struct ieee80211_he_obss_pd *pd = &conf->he_obss_pd;
	bool on = conf->he_support && pd->enable;
	struct b67_sr_srg srg;

	b67_sr_srg_of(&srg, pd);
	if (!sr->sources++) {
		sr->pd = *pd;
		w->on = on;
		w->nsrg_max = b67_sr_nsrg_max(pd);
		w->srg = srg;
		return;
	}
	if (memcmp(pd, &sr->pd, sizeof(*pd)))
		sr->differ = true;
	w->on = w->on && on;
	w->nsrg_max = min(w->nsrg_max, b67_sr_nsrg_max(pd));
	if (!w->srg.on || !srg.on) {
		w->srg = b67_sr_srg_none;
		return;
	}
	w->srg.min = min(w->srg.min, srg.min);
	w->srg.max = min(w->srg.max, srg.max);
	w->srg.colors &= srg.colors;
	w->srg.bssids &= srg.bssids;
}

/*
 * What the BSSes that are on and the associated station interface ask; in
 * AP+STA (ax_apsta), all of them.
 */
static void b67_sr_want(struct b67_wl *wl, struct b67_sr_want *w)
{
	const struct b67_ap *ap = &wl->ap;
	struct b67_sr *sr = &wl->sr;
	const struct b67_bss *bss;
	unsigned int n;

	memset(w, 0, sizeof(*w));
	sr->sources = 0;
	sr->differ = false;
	if (ap->on) {
		b67_sr_take(sr, w, &ap->first->vif->bss_conf);
		for (n = 0; (bss = b67_bss_next_on(ap, &n)); n++)
			b67_sr_take(sr, w, &bss->vif->bss_conf);
	}
	if (wl->mgd.vif && wl->mgd.on)
		b67_sr_take(sr, w, &wl->mgd.vif->bss_conf);
	switch (READ_ONCE(modparam_ax_sr)) {
	case 1:
		w->options = B67_SR_OPTIONS_HE;
		break;
	case 2:
		w->options = B67_SR_OPTIONS_HE_VHT;
		break;
	default:
		w->on = false;
	}
	if (!w->on) {
		w->nsrg_max = B67_SR_PD_MAX;
		w->options = 0;
		w->srg = b67_sr_srg_none;
	}
}

static void b67_sr_word(struct b67_wl *wl, u16 offset, int val)
{
	b67_shm_write16(wl, B67_SHM_SHARED, offset, (u16)(s16)val);
}

static void b67_sr_flag(struct b67_wl *wl, bool on)
{
	u16 hf2 = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2,
			on ? hf2 | B67_HOSTF2_SR : hf2 & ~B67_HOSTF2_SR);
}

/*
 * The SRG's thresholds (2.8 [M]) and bitmaps (2.10 [M]), at once for the
 * microcode: with the MAC suspended, as every PHY write of b67. A core that is
 * not tuned (a failed switch) or a MAC that does not suspend gets the up's
 * thresholds alone, and the bitmaps stay as they are, as after stock's up;
 * @srg is then none. Stock's up writes neither bitmap, nor does b67's PHY
 * init; whether they survive the core's reset is not known (2.10 [U]): every
 * on after an up writes them (b67_sr_down()).
 */
static void b67_sr_srg_write(struct b67_wl *wl, struct b67_sr_srg *srg)
{
	unsigned int i;

	if (!wl->tuned || b67_mac_suspend(wl)) {
		*srg = b67_sr_srg_none;
		b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMIN, srg->min);
		b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMAX, srg->max);
		return;
	}
	b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMIN, srg->min);
	b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMAX, srg->max);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		b67_phy_write(wl, B67_PHY_AX_SRG_COLORS + i,
			      (u16)(srg->colors >> (16 * i)));
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		b67_phy_write(wl, B67_PHY_AX_SRG_BSSIDS + i,
			      (u16)(srg->bssids >> (16 * i)));
	b67_mac_resume(wl);
}

/*
 * The words of @w, with the MAC on, as stock's (sr-twt.md 2.1, 2.4). Off, they
 * are as at stock's up and before SR: the flag clear (0x00a1 at the up,
 * mac-bringup.md U5), 0x3f6 = 0 (read 0 before SR, 2.2) and the block's
 * defaults. On, the block has the threshold, 0x3f6 the options word, and the
 * flag is set: both, as stock's options 1 writes both, until it is known
 * whether one alone enables SR (U-SR2). The order keeps the microcode from
 * SR with a block half written: the flag and 0x3f6 last when on, first when
 * off. Stock's order of the two is not known. The SRG's part, in its place in
 * the block, has its bitmaps too; off, none; @w has what was written. The
 * counters are not written: stock's up clears sr_opp_cnt only (2.2, 4-byte
 * word at 0x3f0).
 */
static void b67_sr_write(struct b67_wl *wl, struct b67_sr_want *w)
{
	if (!w->on) {
		b67_sr_flag(wl, false);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS, 0);
	}
	b67_sr_word(wl, B67_SHM_SH_SR_NSRG_PDMIN, B67_SR_PD_MIN);
	b67_sr_word(wl, B67_SHM_SH_SR_NSRG_PDMAX, w->nsrg_max);
	b67_sr_srg_write(wl, &w->srg);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF, B67_SR_TXPWRREF);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF0, B67_SR_TXPWRREF0);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF0_2, B67_SR_TXPWRREF0);
	if (w->on) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS,
				w->options);
		b67_sr_flag(wl, true);
	}
}

/*
 * With the mutex held: the radio's SR as its interfaces ask it now, written if
 * it changed and the core is up: at a BSS's start and stop, at the
 * association, at the removal of the station interface, and at mac80211's
 * BSS_CHANGED_HE_OBSS_PD. ax_sr is read here. With it 0 from the load, nothing
 * is ever written. An up starts with SR off (b67_sr_down()).
 */
void b67_sr_update(struct b67_wl *wl)
{
	struct b67_sr *sr = &wl->sr;
	struct b67_sr_want w;

	b67_sr_want(wl, &w);
	if (!wl->up)
		return;
	if (!w.on && !sr->on)
		return;
	if (w.on && sr->on && !sr->test && w.nsrg_max == sr->nsrg_max &&
	    w.options == sr->options && b67_sr_srg_same(&w.srg, &sr->srg))
		return;
	b67_sr_write(wl, &w);
	sr->test = false;
	if (!w.on) {
		sr->on = false;
		sr->offs++;
		dev_info(&wl->core->dev, "spatial reuse off\n");
		return;
	}
	if (!sr->on)
		sr->ons++;
	sr->on = true;
	sr->nsrg_max = w.nsrg_max;
	sr->options = w.options;
	sr->srg = w.srg;
	dev_info(&wl->core->dev, "spatial reuse on, of %u interface%s: non-SRG OBSS-PD max %d dBm, SHM 0x%03x 0x%04x, host flags 2 0x%04x\n",
		 sr->sources, sr->sources == 1 ? "" : "s", w.nsrg_max,
		 B67_SHM_SH_SR_OPTIONS, w.options,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2));
	if (w.srg.on)
		dev_info(&wl->core->dev, "spatial reuse's SRG: OBSS-PD min %d max %d dBm, BSS colours 0x%016llx, partial BSSIDs 0x%016llx\n",
			 w.srg.min, w.srg.max, w.srg.colors, w.srg.bssids);
}

/*
 * At the down, with the mutex held and the core still up: SR off, so that
 * the next up starts without it, whether or not 0x3f6 survives a down (U-SR2).
 * mac80211's stop of the BSSes or the station's removal comes first, but not
 * in a restart; its replay gives them again.
 */
void b67_sr_down(struct b67_wl *wl)
{
	struct b67_sr *sr = &wl->sr;
	struct b67_sr_want off = {
		.nsrg_max = B67_SR_PD_MAX,
		.srg = b67_sr_srg_none,
	};

	if (!sr->on)
		return;
	if (wl->up)
		b67_sr_write(wl, &off);
	sr->on = false;
	sr->test = false;
	sr->offs++;
}

/*
 * debugfs: while SR is on, SHM 0x3f6 and the flag as given instead, for the A/B
 * of U-SR2 (sr-twt.md 6); @options -1 for its own again. The next change of
 * SR writes its own. Only the bits of 0x3f6 that stock was seen setting.
 */
int b67_sr_test(struct b67_wl *wl, int options, int flag)
{
	struct b67_sr *sr = &wl->sr;
	int err = 0;

	if (options < -1 || options > B67_SR_OPTIONS_SEEN || flag < 0 ||
	    flag > 1)
		return -EINVAL;
	mutex_lock(&wl->mutex);
	if (!wl->up || !sr->on) {
		err = -EPERM;
		goto out;
	}
	sr->test = options >= 0;
	sr->test_options = sr->test ? options : sr->options;
	sr->test_flag = sr->test ? flag : true;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS,
			sr->test_options);
	b67_sr_flag(wl, sr->test_flag);
	dev_info(&wl->core->dev, "spatial reuse%s: SHM 0x%03x 0x%04x, host flags 2 0x%04x\n",
		 sr->test ? " test" : "", B67_SHM_SH_SR_OPTIONS,
		 sr->test_options,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2));
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/* Of the dump: the words' names, and whether a value is in dBm or a count */
static const struct {
	u16 offset;
	const char *name;
	char kind;			/* 'd' dBm, 'n' a count, else none */
} b67_sr_words[] = {
	{ B67_SHM_SH_SR_NSRG_PDMIN, "nsrg_pdmin", 'd' },
	{ B67_SHM_SH_SR_NSRG_PDMAX, "nsrg_pdmax", 'd' },
	{ B67_SHM_SH_SR_SRG_PDMIN, "srg_pdmin", 'd' },
	{ B67_SHM_SH_SR_SRG_PDMAX, "srg_pdmax", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF, "txpwrref", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF0, "txpwrref0", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF0_2, "txpwrref0", 'd' },
	{ B67_SHM_SH_SR_OPP_CNT, "sr_opp_cnt", 'n' },
	{ B67_SHM_SH_SR_TX_CNT, "sr_tx_cnt", 'n' },
	{ B67_SHM_SH_SR_OPTIONS, "options", 0 },
	{ B67_SHM_SH_HOSTF2, "host flags 2", 0 },
};

/*
 * debugfs: the state, mac80211's settings of the first interface that asks,
 * and the words of a core that is up, read now: the counters are live; the
 * SRG's PHY registers if it is tuned
 */
void b67_sr_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_sr *sr = &wl->sr;
	const struct ieee80211_he_obss_pd *pd = &sr->pd;
	u16 colors[B67_PHY_AX_SRG_REGS], bssids[B67_PHY_AX_SRG_REGS];
	unsigned int i;
	u16 val;

	mutex_lock(&wl->mutex);
	seq_printf(s, "ax_sr %u, SR %s", READ_ONCE(modparam_ax_sr),
		   sr->on ? "on" : "off");
	if (sr->on)
		seq_printf(s, ": non-SRG OBSS-PD max %d dBm, options 0x%04x",
			   sr->nsrg_max, sr->options);
	if (sr->on && sr->srg.on)
		seq_printf(s, ", SRG OBSS-PD min %d max %d dBm, BSS colours 0x%016llx, partial BSSIDs 0x%016llx",
			   sr->srg.min, sr->srg.max, sr->srg.colors,
			   sr->srg.bssids);
	if (sr->test)
		seq_printf(s, ", test options 0x%04x and flag %u",
			   sr->test_options, sr->test_flag);
	seq_printf(s, "; %u times on, %u off\n", sr->ons, sr->offs);
	seq_printf(s, "of %u interface%s", sr->sources,
		   sr->sources == 1 ? "" : "s");
	if (sr->sources)
		seq_printf(s, ", the first's: enable %u, SR Control 0x%02x, non-SRG max offset %u, SRG offsets %u to %u, SRG colours %*phN, SRG partial BSSIDs %*phN%s",
			   pd->enable, pd->sr_ctrl, pd->non_srg_max_offset,
			   pd->min_offset, pd->max_offset,
			   (int)sizeof(pd->bss_color_bitmap),
			   pd->bss_color_bitmap,
			   (int)sizeof(pd->partial_bssid_bitmap),
			   pd->partial_bssid_bitmap,
			   sr->differ ? "; others differ" : "");
	seq_putc(s, '\n');
	if (!wl->up) {
		seq_puts(s, "SHM not read: the core is down\n");
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(b67_sr_words); i++) {
		val = b67_shm_read16(wl, B67_SHM_SHARED,
				     b67_sr_words[i].offset);
		seq_printf(s, "SHM 0x%03x %s 0x%04x", b67_sr_words[i].offset,
			   b67_sr_words[i].name, val);
		if (b67_sr_words[i].kind == 'd')
			seq_printf(s, " (%d dBm)", (s16)val);
		else if (b67_sr_words[i].kind == 'n')
			seq_printf(s, " (%u)", val);
		seq_putc(s, '\n');
	}
	if (!wl->tuned || b67_mac_suspend(wl)) {
		seq_puts(s, "PHY not read\n");
		goto out;
	}
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++) {
		colors[i] = b67_phy_read(wl, B67_PHY_AX_SRG_COLORS + i);
		bssids[i] = b67_phy_read(wl, B67_PHY_AX_SRG_BSSIDS + i);
	}
	b67_mac_resume(wl);
	seq_printf(s, "PHY 0x%04x SRG BSS colours", B67_PHY_AX_SRG_COLORS);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		seq_printf(s, " 0x%04x", colors[i]);
	seq_printf(s, "\nPHY 0x%04x SRG partial BSSIDs", B67_PHY_AX_SRG_BSSIDS);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		seq_printf(s, " 0x%04x", bssids[i]);
	seq_putc(s, '\n');
out:
	mutex_unlock(&wl->mutex);
}

/* The first BSS of the dump without an AP interface: as before a start */
static const struct b67_bss b67_bss_none;

/* Of a BSS's EMA set (b67_ema()) */
static void b67_ema_dump(struct seq_file *s, const struct b67_bss *bss)
{
	const struct b67_beacon *b = &bss->beacon;

	seq_printf(s, "BSS %u: EMA, profile periodicity %u; the template has beacon %u of the set, for TBTT %llu, with the profiles of BSSID indexes %04x\n",
		   bss->idx, b->ema_period, b->ema_turn, b->tbtt, b->profiles);
}

/* Of a BSS's beacons (ax_bcnprot, b67_bcnprot()) */
static const char *b67_bcnprot_state(const struct b67_beacon *b)
{
	if (b->prot)
		return "on: an MME in the template, written for each TBTT";
	if (b->bigtk)
		return "waiting: a BIGTK, no MME in the template yet";
	return "off";
}

static void b67_bcnprot_dump(struct seq_file *s, const struct b67_bss *bss)
{
	const struct b67_beacon *b = &bss->beacon;

	seq_printf(s, "BSS %u: beacon protection %s; %u templates without the MME, of another DTIM count\n",
		   bss->idx, b67_bcnprot_state(b), b->bare);
	seq_printf(s, "BSS %u: %u group frames from mac80211; DTIMs of a protected image: %u with its group bit and none on 0x24, %u without and some\n",
		   bss->idx, b->drained, b->group_none, b->group_wait);
}

/* Of the station interface's power save; with the mutex held */
static void b67_mgd_ps_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_mgd_ps *ps = &wl->mgd.ps;
	u32 macctl = b67_read32(wl, B67_MMIO_MACCTL);

	seq_printf(s, "power save %s, HPS %u, WAKE %u%s%s%s%s, AP's TBTTs %s: Nulls of PM 1 %u, of PM 0 %u, %u PS-Polls, %u dozes, %u DTIMs with group frames, %u HPS cleared at a Null not acked, %u TX statuses with PM\n",
		   ps->conf ? "on" : "off", !!(macctl & B67_MACCTL_HPS),
		   !!(macctl & B67_MACCTL_AWAKE),
		   test_bit(B67_PS_POLL, &ps->flags) ? " (PS-Poll)" : "",
		   test_bit(B67_PS_BEACON, &ps->flags) ? " (DTIM beacon)" : "",
		   test_bit(B67_PS_CAB, &ps->flags) ? " (group frames)" : "",
		   b67_mgd_tdls(wl) ? " (TDLS)" : "",
		   ps->tbtt ? "written" : "not written", ps->nulls[1],
		   ps->nulls[0], ps->polls, ps->dozes, ps->cabs, ps->reverts,
		   b67_tx_status_pm(wl->tx));
	seq_printf(s, "power save TBTT ticks %u (%u after their TBTT; %u STA ticks at DTIM_TBTT), DTIM period %u: %u wakes for a beacon that may be a DTIM's (%u of them not seen), %u group frames in them, %u ended without the last group frame\n",
		   ps->ticks, ps->ticks_late, ps->sta_ticks, ps->dtim_period,
		   ps->waits, ps->unseen, ps->cab_frames, ps->cab_timeouts);
}

/* Of a core that is up */
void b67_ap_dump(struct b67_wl *wl, struct seq_file *s)
{
	struct b67_ap *ap = &wl->ap;
	const struct b67_bss *first = ap->first ?: &b67_bss_none, *bss;
	const struct ieee80211_rate *rate;
	unsigned int slot, i, n;
	u64 tsf;

	mutex_lock(&wl->mutex);
	b67_tsf_read(wl, &tsf);
	if (wl->mgd.vif)
		seq_printf(s, "station interface %s, AID %u: %u beacons of its BSS, TSF offset %d us, %d to %d\n",
			   wl->mgd.on ? "associated" : "not associated",
			   wl->mgd.vif->cfg.aid, wl->mgd.beacons,
			   wl->mgd.offset, wl->mgd.offset_min,
			   wl->mgd.offset_max);
	if (wl->mgd.vif && b67_modparam_ax_staps)
		b67_mgd_ps_dump(wl, s);
	seq_printf(s, "BSS %u %s, interval %u TU, frame of %u bytes, TIM at %u, SSID of %u bytes, template %s%s\n",
		   first->idx, ap->on ? "on" : "off", ap->beacon_int,
		   first->beacon.len, first->beacon.tim,
		   first->beacon.ssid_len,
		   first->beacon.written ? "written" : "default",
		   test_bit(B67_AP_BEACON, &first->dirty) ?
		   ", to be updated" : "");
	seq_printf(s, "interrupts: %u TBTT, %u DTIM_TBTT, %u beacons sent, %u TBTTs merged; %u template updates, %u put off, %u counts written alone; %u DTIMs with group frames\n",
		   ap->tbtt, ap->dtim_tbtt, ap->beacons, ap->merged,
		   first->updates, first->late, first->counts, first->groups);
	if (ap->dtim_tbtt)
		seq_printf(s, "DTIM_TBTT at %u us of the interval, %u to %u\n",
			   ap->dtim_pos, ap->dtim_pos_min, ap->dtim_pos_max);
	if (ap->dtim_tbtt)
		seq_printf(s, "DTIM_TBTT passes after their TBTT or in the %u us before it, with no 0x322: %u; 0x322 written at the fetch of a DTIM's images %u times; protected DTIM images with the group bit and no 0x322 bit by their TBTT: %u; fetches put off for a DTIM's image kept to its TBTT: %u\n",
			   B67_TPL_GUARD_BEFORE_US, ap->dtim_late,
			   ap->group_early, ap->group_missed, ap->dtim_kept);
	if (ap->beacons)
		seq_printf(s, "beacon sent at %d us from the TBTT, %d to %d, %u us on air without FCS\n",
			   ap->sent_pos, ap->sent_pos_min, ap->sent_pos_max,
			   b67_beacon_us(wl, first->beacon.len));
	rate = b67_beacon_rate(wl);
	if (ap->bcn_rate || rate != wl->sband.bitrates)
		seq_printf(s, "beacon rate: %u.%u MBit/s, %s\n",
			   rate->bitrate / 10, rate->bitrate % 10,
			   ap->bcn_rate ? "hostapd's" : "the lowest basic rate");
	seq_printf(s, "PMQ: %u on, %u off, %u other; %u suppressions, slot %d; 0x140 0x%08x\n",
		   ap->pmq_on, ap->pmq_off, ap->pmq_other, ap->suppressions,
		   ap->suppressed, b67_read32(wl, B67_MMIO_PS_STATUS));
	seq_printf(s, "PMQ without a BSS: %u entries since the up, the last 0x%08x\n",
		   ap->pmq_alone, ap->pmq_alone_head);
	seq_printf(s, "TX queues of stations that doze: %u PS-Polls and %u service periods, %u of them without a frame, %u whose last frame was not posted, %u ended by a QoS null; %u frames posted; %u asked for a station awake\n",
		   ap->releases[0], ap->releases[1], ap->release_empty,
		   ap->release_unsent, ap->release_nulls, ap->released,
		   ap->release_awake);
	seq_printf(s, "key word of the group frames: %04x\n", first->key);
	if (b67_modparam_ax_bcnprot) {
		b67_bcnprot_dump(s, first);
		seq_printf(s, "pre-TBTT interrupts of another DTIM count than the TSF's: %u\n",
			   ap->dtim_off);
	}
	if (b67_ema(first->vif))
		b67_ema_dump(s, first);
	if (b67_nontx_on(ap)) {
		seq_printf(s, "BSS %u: group bits of nontransmitted BSSes in its TIM %04x, for the next write %04x\n",
			   first->idx, first->beacon.nontx_in,
			   first->beacon.nontx);
		if (ap->group_tbtt != U64_MAX)
			seq_printf(s, "group frames of nontransmitted BSSes: after the DTIM beacon of TBTT %llu; %u released late\n",
				   ap->group_tbtt, ap->group_late);
		else
			seq_printf(s, "group frames of nontransmitted BSSes: none armed; %u released late\n",
				   ap->group_late);
	}
	for (n = 0; n < B67_MBSS; n++) {
		bss = ap->mbss[n];
		if (!bss)
			continue;
		seq_printf(s, "BSS %u in addition %s, slot 0x%02x, frame of %u bytes, TIM at %u, SSID of %u bytes, template %s%s; %u template updates, %u put off, %u counts written alone, %u DTIMs with group frames; key word %04x\n",
			   b67_bss_idx(bss->vif->addr),
			   bss->on ? "on" : "off", B67_SLOT_MBSS + n,
			   bss->beacon.len, bss->beacon.tim,
			   bss->beacon.ssid_len,
			   bss->beacon.written ? "written" : "not in use",
			   test_bit(B67_AP_BEACON, &bss->dirty) ?
			   ", to be updated" : "",
			   bss->updates, bss->late, bss->counts, bss->groups,
			   bss->key);
		if (b67_modparam_ax_bcnprot)
			b67_bcnprot_dump(s, bss);
		if (bss->on && b67_ema(bss->vif))
			b67_ema_dump(s, bss);
		if (bss->tx)
			seq_printf(s, "BSS %u nontransmitted, BSSID index %u of BSS %u: %u group frames held by the host%s, %u posted at %u releases\n",
				   bss->idx, bss->bssid_index, bss->tx->idx,
				   b67_tx_group_held(wl->tx, bss->idx),
				   bss->group_armed ?
				   ", in the TIM of the next DTIM beacon" : "",
				   bss->group_frames, bss->groups);
		else if (bss->on && b67_nontx_on(ap))
			seq_printf(s, "BSS %u: group bits of nontransmitted BSSes in its TIM %04x, for the next write %04x\n",
				   bss->idx, bss->beacon.nontx_in,
				   bss->beacon.nontx);
		if (!bss->on)
			continue;
		b67_dump_shm(wl, s, "its template length",
			     B67_SHM_SH_TPL_LEN(bss->idx), 1);
		b67_dump_shm(wl, s, "its group frame ID",
			     B67_SHM_SH_MCASTCOOKIE(bss->idx), 1);
		b67_dump_shm(wl, s, "its SSID lengths",
			     B67_SHM_SH_SSIDLEN(bss->idx) & ~1, 1);
	}
	if (wl->power != INT_MAX)
		seq_printf(s, "power limit: %d dBm\n", wl->power);
	seq_printf(s, "TX power inserted: %u frames; %u protected action frames not read\n",
		   atomic_read(&wl->tpc_filled), atomic_read(&wl->tpc_unread));
	seq_printf(s, "RTS threshold: %u\n", wl->rts_thresh);
	b67_phy_ax_dump(wl, s);
	if (wl->tuned && !wl->visit && !b67_mac_suspend(wl)) {
		u16 loop[B67_PHY_AX_CORES];

		b67_phy_ax_power_loop(wl, loop);
		b67_mac_resume(wl);
		seq_printf(s, "TX power loop now: 0x%04x 0x%04x, index %u %u, estimate %u %u (0.25 dBm)\n",
			   loop[0], loop[1],
			   (unsigned int)FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, loop[0]),
			   (unsigned int)FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, loop[1]),
			   loop[0] & 0xff, loop[1] & 0xff);
	}
	seq_printf(s, "TX cores: 0x%x\n", wl->ax.txchain);
	seq_printf(s, "RX cores: 0x%x\n", wl->ax.rxchain);
	b67_dump_shm(wl, s, "TX cores of the beacons", B67_SHM_SH_UNK_0D0, 1);
	b67_dump_shm(wl, s, "TX cores, with 0x398 and 0x39a", 0x0394, 5);
	b67_dump_shm(wl, s, "of the last change of the cores", 0x20a2, 1);
	if (wl->tuned && !wl->visit && !b67_mac_suspend(wl)) {
		u16 regs[3];

		b67_phy_ax_cores_regs(wl, regs);
		b67_mac_resume(wl);
		seq_printf(s, "TX cores now: RF sequencer 0x%04x, table gate 0x%04x\n",
			   regs[0], regs[1]);
		seq_printf(s, "RX cores now: 0x%04x (P 0x160)\n", regs[2]);
	}
	seq_printf(s, "TSF %llu; maccontrol 0x%08x, interrupts 0x%08x mask 0x%08x, TBTT 0x%08x 0x%08x\n",
		   tsf, b67_read32(wl, B67_MMIO_MACCTL),
		   b67_read32(wl, B67_MMIO_GEN_IRQ_REASON),
		   b67_read32(wl, B67_MMIO_GEN_IRQ_MASK),
		   b67_read32(wl, B67_MMIO_TSF_CFP_REP),
		   b67_read32(wl, B67_MMIO_TSF_CFP_START));

	b67_dump_shm(wl, s, "host flags 1", B67_SHM_SH_HOSTF1, 1);
	b67_dump_shm(wl, s, "host flags 5", B67_SHM_SH_HOSTF5, 1);
	b67_dump_shm(wl, s, "slot time", B67_SHM_SH_SLOTT, 1);
	seq_printf(s, "slot time register: %04x\n",
		   b67_read16(wl, B67_MMIO_IFSSLOT));
	if (ap->first)
		seq_printf(s, "mac80211: CTS protection %u (%s), short preamble %u (%s), short slot %u\n",
			   first->vif->bss_conf.use_cts_prot,
			   b67_modparam_ax_erp ? "ax_erp" : "not done",
			   first->vif->bss_conf.use_short_preamble,
			   b67_modparam_ax_cckshort ? "ax_cckshort" :
						      "not used",
			   first->vif->bss_conf.use_short_slot);
	b67_dump_shm(wl, s, "DTIM period", B67_SHM_SH_DTIMPER, 1);
	b67_dump_shm(wl, s, "TSF offset", B67_SHM_SH_BTSFOFF, 1);
	b67_dump_shm(wl, s, "TIM position", B67_SHM_SH_TIMBPOS, 1);
	b67_dump_shm(wl, s, "air time", B67_SHM_SH_BEACUS, 1);
	b67_dump_shm(wl, s, "pre-TBTT", B67_SHM_SH_PRETBTT, 1);
	b67_dump_shm(wl, s, "PHY control", B67_SHM_SH_BEACPHYCTL2, 2);
	b67_dump_shm(wl, s, "PHY control", B67_SHM_SH_BEACPHYCTL_AC, 3);
	b67_dump_shm(wl, s, "power", B67_SHM_SH_BEACPWR, 1);
	b67_dump_shm(wl, s, "template length",
		     B67_SHM_SH_TPL_LEN(first->idx), 1);
	b67_dump_shm(wl, s, "basic rates", B67_SHM_SH_OFDMBASIC + 2 * 8,
		     8);
	b67_dump_shm(wl, s, "basic CCK rates", B67_SHM_SH_CCKBASIC, 16);
	for (i = 0; i < B67_RATES_CCK; i++)
		b67_dump_shm(wl, s, "power of a CCK response",
			     B67_SHM_SH_PWR_CCK1 +
			     i * B67_SHM_SH_PWR_CCK_STEP, 1);
	b67_dump_shm(wl, s, "retry limits", B67_SHM_SH_TXLMT, 4);
	b67_dump_shm(wl, s, "address", B67_SHM_SH_BSS_ADDR, 3);
	b67_dump_shm(wl, s, "BSSes", B67_SHM_SH_N_BSS, 1);
	b67_dump_shm(wl, s, "BSS mask", B67_SHM_SH_BSS_MASK, 1);
	b67_dump_shm(wl, s, "BSSes, group bits, template end",
		     B67_SHM_SH_N_BSS2, 3);
	b67_dump_shm(wl, s, "group frame ID",
		     B67_SHM_SH_MCASTCOOKIE(first->idx), 1);
	b67_dump_shm(wl, s, "SSID lengths",
		     B67_SHM_SH_SSIDLEN(first->idx) & ~1, 1);
	b67_dump_shm(wl, s, "interface", B67_SHM_SH_MACADDR, 3);
	b67_dump_shm(wl, s, "BSSID", B67_SHM_SH_BSSID, 3);
	seq_printf(s, "DTIM count: %04x\nSSID entry:",
		   b67_shm_read16(wl, B67_SHM_SCRATCH, B67_SHM_SC_DTIMC));
	for (i = 0; i < B67_SRCHM_STRIDE; i++)
		seq_printf(s, " %08x",
			   b67_shm_read32(wl, B67_SHM_SRCHM,
					  first->idx * B67_SRCHM_STRIDE + i));
	seq_printf(s, "\nPMQ station entry: %08x %08x\n",
		   b67_shm_read32(wl, B67_SHM_PMQ_STA, 0),
		   b67_shm_read32(wl, B67_SHM_PMQ_STA, 1));
	b67_dump_amt(wl, s, B67_AMT_BSSID);
	b67_dump_amt(wl, s, B67_AMT_SELF);
	seq_printf(s, "kept for frames in flight: %u slots, %u keys; %u new keys refused for it\n",
		   ap->kept_slots, ap->kept_keys, ap->keys_refused);
	if (b67_modparam_ax_ptk0)
		seq_printf(s, "replaced pairwise keys: %u, of which %u waited for frames in flight, %u switched to after them, %u taken away before\n",
			   ap->keys_replaced, ap->keys_waited,
			   ap->keys_switched, ap->keys_cancelled);
	seq_printf(s, "AMT rows of an address in two slots, moved: %u\n",
		   ap->rows_moved);
	for_each_set_bit(slot, ap->kept, B67_STAS)
		seq_printf(s, "slot %u kept%s: %u frames in flight\n", slot,
			   test_bit(slot, ap->key_kept) ? " with its key" : "",
			   b67_tx_slot_pending(wl->tx, slot));
	for_each_set_bit(slot, ap->slots, B67_STAS) {
		seq_printf(s, "station slot %u: %u frames in flight%s%s%s\n",
			   slot, b67_tx_slot_pending(wl->tx, slot),
			   test_bit(slot, ap->dozing) ? ", dozes" : "",
			   test_bit(slot, ap->key_kept) ?
			   ", a key is kept for some" : "",
			   test_bit(slot, ap->rows) ? "" :
			   ", its address in another slot's AMT row");
		b67_dump_amt(wl, s, slot);
		b67_dump_shm(wl, s, "", B67_SHM_SH_STA_UNK(slot), 1);
		b67_dump_shm(wl, s, "key word",
			     B67_SHM_SH_KEYW_STA(slot), 1);
	}
	b67_dump_tpl(wl, s, B67_TPL(first->idx),
		     B67_TPL_HDR + first->beacon.len);
	mutex_unlock(&wl->mutex);
}

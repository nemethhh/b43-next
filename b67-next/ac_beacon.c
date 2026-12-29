// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The beacons of the BCM4366c0 (802.11 core rev 65), docs/b67-4366c0.md.
 * The microcode sends them from one of two templates. It writes the timestamp,
 * the DTIM count and the TIM's group bit, set when the group FIFO has frames.
 */

#include <linux/bitfield.h>
#include <linux/etherdevice.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac_beacon.h"
#include "b67.h"
#include "beacon.h"
#include "lmac.h"
#include "main.h"
#include "phy_ac.h"
#include "xmit.h"

/* The two templates: 12 bytes with the PLCP header first, then the frame */
#define B67_AC_TPL(i)		(0x0200 + 0x0280 * (i))
#define B67_AC_TPL_SIZE		0x0280
#define B67_AC_TPL_HDR		12
#define B67_AC_SH_TPL_LEN(i)	(0x0018 + 2 * (i))
/*
 * Set by the host with a new template. The microcode takes it soon, not at the
 * next beacon, and clears the flag of the one before: one stays set
 */
#define B67_AC_MACCMD_TPL(i)	BIT(i)

/* OFDM on the four RF cores. The init's 0x0044 makes PHY TX errors */
#define B67_AC_BEACPHYCTL	0x03c5
/*
 * At 160 MHz of 0 and 1, which have the lower half with the primary channel,
 * as the microcode's own frames there (0x0098). Inference: no trace has a
 * beacon at 160 MHz.
 */
#define B67_AC_BEACPHYCTL_160	0x00c5
/* Of a CCK beacon, at 1 Mbit/s the firmware's (trace A) */
#define B67_AC_BEACPHYCTL_CCK	0x03c4
/*
 * From the start of a frame at 6 Mbit/s to its timestamp, in us, as
 * B67_BTSFOFF_OFDM. The init's 0x183 is that of 1 Mbit/s, which the
 * firmware writes on 2.4 GHz (trace A). As in the AX part, another rate has
 * that of its modulation.
 */
#define B67_AC_BTSFOFF		0x003a
#define B67_AC_BTSFOFF_CCK	0x0183
/*
 * Beside a joined station the TSF can be that of its AP. Then our beacon goes
 * out this many us before that AP's, not at the same moment
 */
#define B67_AC_TBTT_EARLY	25600
#define B67_AC_HOSTF5_PROBE_REQ	0x8000	/* The microcode keeps them */

/*
 * The microcode's mode for several BSSes, read in a trace of the firmware with
 * two of them. idx is the BSS's place: 0, 1, 2 and 7 were seen. The templates
 * are at B67_AC_TPL(idx), one for each BSS.
 */
#define B67_AC_HOSTF1_MBSS	0x0004
#define B67_AC_SH_MBSS_LEN(idx)	(0x0160 + 2 * (idx))
/*
 * The time the microcode tries to answer a probe request, in us: b43's
 * PRMAXTIME, brcmsmac's M_PRS_MAXTIME. 0 is no limit, 1 is too short for any
 */
#define B67_AC_SH_PRMAXTIME	0x0074
#define B67_AC_SH_BSS_ADDR	0x0308	/* Three halfwords, 0 with one BSS */
#define B67_AC_SH_N_BSS		0x030e
#define B67_AC_SH_BSS_MASK	0x0314	/* 7 */
#define B67_AC_SH_UNK_31A	0x031a	/* 5000 */
#define B67_AC_SH_N_BSS2	0x0320	/* The same number */
#define B67_AC_SH_GROUP		0x0322	/* A bit a BSS with group frames */
#define B67_AC_SH_TPL_END	0x0324	/* 0x1600 */
#define B67_AC_SH_COOKIE(idx)	(0x0348 + 2 * (idx))
#define B67_AC_COOKIE_NONE	0xffff
#define B67_AC_SH_SSIDLEN(idx)	(0x0368 + (idx))	/* A byte, 0: no BSS */
#define B67_AC_MMIO_PRETBTT	0x0612
#define B67_AC_PRETBTT_US	5000

/* A template that the microcode does not need, or -1 */
static int b67_ac_tpl_find(struct b67_wl *wl)
{
	u32 cmd = b67_read32(wl, B67_MMIO_MACCMD);

	if (!(cmd & B67_AC_MACCMD_TPL(0)))
		return 0;
	return cmd & B67_AC_MACCMD_TPL(1) ? -1 : 1;
}

/*
 * With several BSSes the microcode takes a name of no bytes as no BSS, and adds
 * the name's length to the place of the TIM. So a hidden name is sent as zeros
 * of its length, as hostapd's ignore_broadcast_ssid=2. It may free the skb.
 */
static struct sk_buff *b67_ac_beacon_ssid(struct sk_buff *skb,
					  const struct ieee80211_vif *vif,
					  u16 *tim)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	unsigned int pos, len = vif->cfg.ssid_len;
	const struct element *ssid;

	ssid = cfg80211_find_elem(WLAN_EID_SSID, skb->data + ies,
				  skb->len - ies);
	if (!ssid || ssid->datalen)
		return skb;
	pos = ssid->data - skb->data;
	if (skb_cow_head(skb, len)) {
		dev_kfree_skb(skb);
		return NULL;
	}
	skb_push(skb, len);
	memmove(skb->data, skb->data + len, pos);
	skb->data[pos - 1] = len;
	memset(skb->data + pos, 0, len);
	*tim += len;
	return skb;
}

/*
 * The beacons' rate: on 2.4 GHz the lowest basic one, as mac80211's
 * (rc_send_low_basicrate()), brcmsmac's and b67_beacon_rate(), else 6 Mbit/s.
 * One for all BSSes, as there is one PHY control word: @conf is the first's.
 */
static u16 b67_ac_beacon_rate(struct b67_wl *wl,
			      const struct ieee80211_bss_conf *conf)
{
	const struct ieee80211_supported_band *band =
		wl->hw->wiphy->bands[NL80211_BAND_2GHZ];

	if (!b67_chanspec_2g(wl->chanspec))
		return B67_OFDM_RATE_6MB;
	return band->bitrates[conf->basic_rates ? __ffs(conf->basic_rates) : 0].hw_value;
}

static bool b67_ac_beacon_cck(struct b67_wl *wl,
			      const struct ieee80211_bss_conf *conf)
{
	return FIELD_GET(B67_RATE_FORMAT, b67_ac_beacon_rate(wl, conf)) ==
	       B67_FORMAT_CCK;
}

/* With each template, whose PLCP header has the rate */
static void b67_ac_beacon_phyctl(struct b67_wl *wl,
				 const struct ieee80211_bss_conf *conf)
{
	if (b67_chanspec_2g(wl->chanspec))
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC,
				b67_ac_beacon_cck(wl, conf) ?
				B67_AC_BEACPHYCTL_CCK : B67_AC_BEACPHYCTL);
}

/* mac80211's beacon of now, in whole words, and the header of its template */
static struct sk_buff *b67_ac_beacon_get(struct b67_wl *wl,
					 struct ieee80211_vif *vif, bool mbss,
					 u16 rate, u8 *hdr, u16 *tim,
					 unsigned int *len)
{
	struct sk_buff *skb;
	u16 tim_len;

	skb = ieee80211_beacon_get_tim(wl->hw, vif, tim, &tim_len, 0);
	if (skb && mbss)
		skb = b67_ac_beacon_ssid(skb, vif, tim);
	if (!skb)
		return NULL;
	*len = skb->len;
	if (*len > B67_AC_TPL_SIZE - B67_AC_TPL_HDR) {
		dev_warn_once(&wl->core->dev, "a beacon of %u bytes\n", *len);
		dev_kfree_skb(skb);
		return NULL;
	}
	/* It frees the skb when it fails */
	if (skb_padto(skb, ALIGN(*len, sizeof(u32))))
		return NULL;
	put_unaligned_le32(b67_plcp_legacy(*len + FCS_LEN, rate), hdr);
	return skb;
}

/* mac80211's beacon of now to a template: false, if none is free */
bool b67_ac_beacon_update(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	u8 hdr[B67_AC_TPL_HDR] = {};
	int tpl = b67_ac_tpl_find(wl);
	struct sk_buff *skb;
	unsigned int len;
	u16 tim;

	if (tpl < 0)
		return false;
	skb = b67_ac_beacon_get(wl, vif, false,
				b67_ac_beacon_rate(wl, &vif->bss_conf), hdr,
				&tim, &len);
	if (!skb)
		return true;
	b67_tpl_write(wl, B67_AC_TPL(tpl), hdr, sizeof(hdr));
	b67_tpl_write(wl, B67_AC_TPL(tpl) + sizeof(hdr), skb->data, len);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TIMBPOS,
			sizeof(hdr) + tim);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_TPL_LEN(tpl),
			sizeof(hdr) + len);
	b67_ac_beacon_phyctl(wl, &vif->bss_conf);
	b67_maskset32(wl, B67_MMIO_MACCMD, ~0, B67_AC_MACCMD_TPL(tpl));
	dev_kfree_skb(skb);
	return true;
}

/* If the next beacon is a DTIM one, by the microcode's count */
bool b67_ac_beacon_dtim_next(struct b67_wl *wl)
{
	return b67_shm_read16(wl, B67_SHM_SCRATCH, B67_SHM_SC_DTIMC) == 1 ||
	       b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_DTIMPER) == 1;
}

/*
 * PHY control word 1: the primary channel, as in the frames; and word 0, which
 * differs at 160 MHz, and which b67_phy_ac sets to CCK on another 2.4 GHz
 * channel. @conf: of the first BSS that is on, or NULL
 */
void b67_ac_beacon_chan(struct b67_wl *wl,
			const struct ieee80211_bss_conf *conf)
{
	if (conf)
		b67_ac_beacon_phyctl(wl, conf);
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_160) &&
	    !b67_chanspec_2g(wl->chanspec))
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC,
				b67_phy_ac_160(wl->chanspec) ?
				B67_AC_BEACPHYCTL_160 : B67_AC_BEACPHYCTL);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPWROFF_AC,
			FIELD_GET(B67_CHANSPEC_SB, wl->chanspec));
}

/* What the timestamp is ahead of the TSF. @joined: beside a joined station */
void b67_ac_beacon_tsf(struct b67_wl *wl, const struct ieee80211_bss_conf *conf,
		       bool joined)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BTSFOFF,
			(joined ? B67_AC_TBTT_EARLY : 0) +
			(b67_ac_beacon_cck(wl, conf) ? B67_AC_BTSFOFF_CCK :
						       B67_AC_BTSFOFF));
}

/* With a beacon in a template. @joined: beside a joined station */
void b67_ac_bss_start(struct b67_wl *wl, const struct ieee80211_bss_conf *conf,
		      bool joined)
{
	const u16 early = joined ? B67_AC_TBTT_EARLY : 0;

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_DTIMPER,
			conf->dtim_period);
	if (!b67_chanspec_2g(wl->chanspec))
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC,
				B67_AC_BEACPHYCTL);
	b67_ac_beacon_tsf(wl, conf, joined);
	b67_ac_beacon_chan(wl, conf);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5,
			b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5) &
			~B67_AC_HOSTF5_PROBE_REQ);

	/* After an AP's scan the TSF is not 0 */
	b67_tbtt_next(wl, conf->beacon_int, early);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
}

void b67_ac_bss_stop(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP, 0);
}

/* The mode has no template for the microcode's probe responses */
void b67_ac_mbss_no_probe_resp(struct b67_wl *wl)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_PRMAXTIME, 1);
}

/*
 * Into the mode, before the first BSS's beacon. The order of the cells is the
 * firmware's. hostapd answers the probe requests, as without the mode. But in
 * the mode the microcode tries it too, without end, with the templates from
 * B67_AC_SH_TPL_END on, which are not written: so no time for it.
 */
int b67_ac_mbss_start(struct b67_wl *wl, struct b67_ac_mbss *m)
{
	unsigned int i;
	int err;

	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_UNK_31A,
			B67_AC_PRETBTT_US);
	for (i = 0; i < B67_AC_PLACES; i += 2)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_SSIDLEN(i), 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_TPL_END,
			B67_AC_TPL(B67_AC_PLACES));
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_BSS_MASK,
			B67_AC_PLACES - 1);
	for (i = 0; i < ETH_ALEN; i += 2)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_BSS_ADDR + i, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_GROUP, 0);
	b67_ac_mbss_no_probe_resp(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1,
			b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1) |
			B67_AC_HOSTF1_MBSS);
	m->pretbtt = b67_read16(wl, B67_AC_MMIO_PRETBTT);
	m->pretbtt_shm = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_PRETBTT);
	b67_write16(wl, B67_AC_MMIO_PRETBTT, B67_AC_PRETBTT_US);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PRETBTT,
			B67_AC_PRETBTT_US);
	b67_lmac_resume(wl);
	return 0;
}

/*
 * Out of the mode, with no beacon on: a station can come next. The firmware
 * leaves it only with an init.
 */
int b67_ac_mbss_stop(struct b67_wl *wl, const struct b67_ac_mbss *m)
{
	int err;

	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1,
			b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1) &
			~B67_AC_HOSTF1_MBSS);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_PRMAXTIME, 0);
	b67_write16(wl, B67_AC_MMIO_PRETBTT, m->pretbtt);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PRETBTT, m->pretbtt_shm);
	b67_lmac_resume(wl);
	return 0;
}

/*
 * The address that two interfaces have but for the place. In the mode the
 * microcode acknowledges by it for the one without a row of the address match
 * table: another BSS, as the firmware does, or a station (board test).
 */
void b67_ac_mbss_addr(struct b67_wl *wl, const struct ieee80211_vif *vif)
{
	u8 addr[ETH_ALEN];

	ether_addr_copy(addr, vif->addr);
	addr[ETH_ALEN - 1] -= b67_ac_place(vif);
	b67_write_addr(wl, B67_AC_SH_BSS_ADDR, addr);
}

/*
 * A BSS's name, before b67_ac_mbss_beacons() has its beacon. The other BSSes'
 * beacons stay on. @two: it or another interface needs b67_ac_mbss_addr().
 */
int b67_ac_mbss_add(struct b67_wl *wl, const struct ieee80211_vif *vif,
		    bool two)
{
	const unsigned int idx = b67_ac_place(vif);
	int err;

	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	b67_write_ssid(wl, idx, vif->cfg.ssid, vif->cfg.ssid_len);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_COOKIE(idx),
			B67_AC_COOKIE_NONE);
	if (two)
		b67_ac_mbss_addr(wl, vif);
	b67_lmac_resume(wl);
	return 0;
}

/* A BSS stops, @left stay on: the firmware leaves another one's cells */
int b67_ac_mbss_del(struct b67_wl *wl, const struct ieee80211_vif *vif,
		    unsigned int left)
{
	int err;

	err = b67_lmac_suspend(wl);
	if (err)
		return err;
	b67_ssid_len(wl, b67_ac_place(vif), 0, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_N_BSS, left);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_N_BSS2, left);
	b67_lmac_resume(wl);
	return 0;
}

/* The ID of the last group frame of the BSS at @place, before a DTIM beacon */
void b67_ac_mbss_cookie(struct b67_wl *wl, unsigned int place, u16 id)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_COOKIE(place), id);
}

/* After the TX statuses of the frames */
void b67_ac_mbss_cookies_clear(struct b67_wl *wl, unsigned long places)
{
	unsigned int i;

	for_each_set_bit(i, &places, B67_AC_PLACES)
		b67_ac_mbss_cookie(wl, i, B67_AC_COOKIE_NONE);
}

/* The BSSes with group frames after the next beacon, a DTIM one */
void b67_ac_mbss_groups(struct b67_wl *wl, u16 places)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_GROUP, places);
}

/*
 * The beacons of all BSSes, in the time from the interrupt before the TBTT to
 * the TBTT: each BSS has one template only. The microcode adds the length of
 * the name to its one TIM position. The firmware writes the number of BSSes
 * before each TBTT.
 */
void b67_ac_mbss_beacons(struct b67_wl *wl, struct ieee80211_vif *const *aps)
{
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.beacon.variable);
	u8 hdr[B67_AC_TPL_HDR] = {};
	const struct element *ssid;
	unsigned int i, idx, len;
	u16 tim, pos, first = 0;
	struct sk_buff *skb;
	u8 ssid_len;

	for (i = 0; i < B67_AC_BSSES && aps[i]; i++) {
		/* The last one before a channel switch stays */
		if (aps[i]->bss_conf.csa_active &&
		    ieee80211_beacon_cntdwn_is_complete(aps[i], 0)) {
			ieee80211_csa_finish(aps[i], 0);
			continue;
		}
		skb = b67_ac_beacon_get(wl, aps[i], true,
					b67_ac_beacon_rate(wl, &aps[0]->bss_conf),
					hdr, &tim, &len);
		if (!skb)
			return;
		ssid = cfg80211_find_elem(WLAN_EID_SSID, skb->data + ies,
					  len - ies);
		ssid_len = ssid ? ssid->datalen : 0;
		pos = sizeof(hdr) + tim - ssid_len;
		if (first && pos != first) {
			dev_err_ratelimited(&wl->core->dev, "another beacon: TIM at %u less the name, not at %u\n",
					    pos, first);
			dev_kfree_skb(skb);
			return;
		}
		first = pos;
		idx = b67_ac_place(aps[i]);
		b67_tpl_write(wl, B67_AC_TPL(idx), hdr, sizeof(hdr));
		b67_tpl_write(wl, B67_AC_TPL(idx) + sizeof(hdr), skb->data,
			      len);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_MBSS_LEN(idx),
				sizeof(hdr) + len);
		b67_ssid_len(wl, idx, 0, ssid_len);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TIMBPOS, pos);
		b67_ac_beacon_phyctl(wl, &aps[0]->bss_conf);
		dev_kfree_skb(skb);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_N_BSS, i);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_N_BSS2, i);
}

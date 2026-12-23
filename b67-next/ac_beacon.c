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
#include "main.h"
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
/* On 2.4 GHz CCK, at 1 Mbit/s: the firmware's (trace A) */
#define B67_AC_BEACPHYCTL_2G	0x03c4
/*
 * From the start of a frame at 6 Mbit/s to its timestamp, in us, as
 * B67_BTSFOFF_OFDM. The init's 0x183 is that of 1 Mbit/s, which the
 * firmware writes on 2.4 GHz (trace A).
 */
#define B67_AC_BTSFOFF		0x003a
#define B67_AC_BTSFOFF_2G	0x0183
#define B67_AC_HOSTF5_PROBE_REQ	0x8000	/* The microcode keeps them */

/* A template that the microcode does not need, or -1 */
static int b67_ac_tpl_find(struct b67_wl *wl)
{
	u32 cmd = b67_read32(wl, B67_MMIO_MACCMD);

	if (!(cmd & B67_AC_MACCMD_TPL(0)))
		return 0;
	return cmd & B67_AC_MACCMD_TPL(1) ? -1 : 1;
}

/* mac80211's beacon of now to a template: false, if none is free */
bool b67_ac_beacon_update(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	u8 hdr[B67_AC_TPL_HDR] = {};
	int tpl = b67_ac_tpl_find(wl);
	struct sk_buff *skb;
	u16 tim, tim_len;
	unsigned int len;

	if (tpl < 0)
		return false;
	skb = ieee80211_beacon_get_tim(wl->hw, vif, &tim, &tim_len, 0);
	if (!skb)
		return true;
	len = skb->len;
	if (len > B67_AC_TPL_SIZE - B67_AC_TPL_HDR) {
		dev_warn_once(&wl->core->dev, "a beacon of %u bytes\n", len);
		dev_kfree_skb(skb);
		return true;
	}
	/* Whole words. It frees the skb when it fails */
	if (skb_padto(skb, ALIGN(len, sizeof(u32))))
		return true;
	put_unaligned_le32(b67_plcp_legacy(len + FCS_LEN,
					   b67_chanspec_2g(wl->chanspec) ?
					   B67_CCK_RATE_1MB : B67_OFDM_RATE_6MB),
			   hdr);
	b67_tpl_write(wl, B67_AC_TPL(tpl), hdr, sizeof(hdr));
	b67_tpl_write(wl, B67_AC_TPL(tpl) + sizeof(hdr), skb->data, len);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TIMBPOS,
			sizeof(hdr) + tim);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_AC_SH_TPL_LEN(tpl),
			sizeof(hdr) + len);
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

/* PHY control word 1: the primary channel, as in the frames */
void b67_ac_beacon_chan(struct b67_wl *wl)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPWROFF_AC,
			FIELD_GET(B67_CHANSPEC_SB, wl->chanspec));
}

/* With a beacon in a template */
void b67_ac_bss_start(struct b67_wl *wl, const struct ieee80211_bss_conf *conf)
{
	const bool g = b67_chanspec_2g(wl->chanspec);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_DTIMPER,
			conf->dtim_period);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC,
			g ? B67_AC_BEACPHYCTL_2G : B67_AC_BEACPHYCTL);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BTSFOFF,
			g ? B67_AC_BTSFOFF_2G : B67_AC_BTSFOFF);
	b67_ac_beacon_chan(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5,
			b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5) &
			~B67_AC_HOSTF5_PROBE_REQ);

	/* The first TBTT. If it is over, the core goes on from it */
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, conf->beacon_int << 16);
	b67_write32(wl, B67_MMIO_TSF_CFP_START, conf->beacon_int << 10);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AP);
}

void b67_ac_bss_stop(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP, 0);
}

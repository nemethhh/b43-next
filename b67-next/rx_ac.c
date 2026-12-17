// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The BCM4366c0's receive, 802.11 core rev 65. The buffers stay in their ring
 * and mapped: each frame is copied out of them into an skb. Its RX header is
 * that of b43's AC cores (struct b43_rxhdr_fw4, format_598).
 */

#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/dma-mapping.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"
#include "b67.h"
#include "dma.h"
#include "main.h"
#include "phy_ax.h"
#include "plcp.h"
#include "rx_ac.h"

#define B67_AC_RX_BUF_SIZE	2048
#define B67_AC_RX_OFFSET	48	/* From a buffer's start to the frame */
#define B67_AC_RX_PAD		2
/* Of the RX header's length: the pad, the PLCP header and the MPDU */
#define B67_AC_RX_LEN_MIN	(B67_AC_RX_PLCP_LEN + FCS_LEN)
#define B67_AC_RX_LEN_MAX	(B67_AC_RX_PAD + B67_AC_RX_PLCP_LEN + \
				 IEEE80211_MAX_MPDU_LEN_VHT_11454)

struct b67_ac_rxhdr {
	__le16 len;
	u8 piece;		/* Not the last one of an A-MSDU, see below */
	u8 unk_03;
	__le16 phy_status0;
	u8 unk_06[3];
	s8 power[4];		/* Of each RF core, in dBm */
	u8 unk_0d[3];
	__le32 mac_status;
	__le16 mac_time;	/* The low half of the TSF */
	__le16 chanspec;	/* The microcode's, shared memory 0xa0 */
} __packed;

/* A piece has only these, in the place of phy_status0, and a time */
#define B67_AC_RXPC_FIRST	0x0002
#define B67_AC_RXPC_NUM		0xff00

#define B67_AC_RXPS0_KIND	0x0003
#define B67_AC_RXPS0_VALID	0x0020	/* With the power */
#define B67_AC_RXMS_FCSERR	0x00000001
#define B67_AC_RXMS_PAD		0x00000004
#define B67_AC_RXMS_AMSDU	0x00010000	/* The last piece of one */

static void b67_ac_rx_unmap(struct b67_wl *wl, struct b67_ac_rx *rx,
			    unsigned int slot)
{
	dma_unmap_single(wl->core->dma_dev, rx->buf[slot].dma,
			 B67_AC_RX_BUF_SIZE, DMA_BIDIRECTIONAL);
	kfree(rx->buf[slot].data);
	rx->buf[slot].data = NULL;
}

void b67_ac_rx_free(struct b67_wl *wl, struct b67_ac_rx *rx)
{
	unsigned int i;

	dev_kfree_skb_any(rx->amsdu);
	rx->amsdu = NULL;
	for (i = 0; i < B67_AC_RX_SLOTS; i++)
		if (rx->buf[i].data)
			b67_ac_rx_unmap(wl, rx, i);
}

int b67_ac_rx_alloc(struct b67_wl *wl, struct b67_ac_rx *rx, unsigned int fifo,
		    struct b67_dmadesc64 *ring, u64 bus_addr)
{
	struct device *dev = wl->core->dma_dev;
	unsigned int i;
	u64 addr;
	u8 *data;

	BUILD_BUG_ON(B67_AC_RX_SLOTS * sizeof(*ring) != B67_AC_RING_SIZE);
	rx->ring = ring;
	rx->base = lower_32_bits(bus_addr);
	rx->mmio = B67_MMIO_RCV(fifo);
	rx->slot = 0;
	for (i = 0; i < B67_AC_RX_SLOTS; i++) {
		data = kzalloc(B67_AC_RX_BUF_SIZE, GFP_KERNEL);
		if (!data)
			goto err;
		rx->buf[i].dma = dma_map_single(dev, data, B67_AC_RX_BUF_SIZE,
						DMA_BIDIRECTIONAL);
		if (dma_mapping_error(dev, rx->buf[i].dma)) {
			kfree(data);
			goto err;
		}
		rx->buf[i].data = data;
		addr = b67_ac_bus_addr(wl, rx->buf[i].dma);
		ring[i].control0 = i < B67_AC_RX_SLOTS - 1 ? 0 :
				   cpu_to_le32(B67_DMA64_DCTL0_DTABLEEND);
		ring[i].control1 = cpu_to_le32(B67_AC_RX_BUF_SIZE);
		ring[i].address_low = cpu_to_le32(lower_32_bits(addr));
		ring[i].address_high = cpu_to_le32(upper_32_bits(addr));
	}
	return 0;

err:
	b67_ac_rx_free(wl, rx);
	return -ENOMEM;
}

/* Where the core stops: the address of the descriptor before the next one */
u32 b67_ac_rx_last(const struct b67_ac_rx *rx)
{
	unsigned int last = (rx->slot + B67_AC_RX_SLOTS - 1) % B67_AC_RX_SLOTS;

	return rx->base + last * sizeof(*rx->ring);
}

/*
 * The next buffer's first @len bytes to @skb, if there is one. The buffer goes
 * back to the core without a length, so that one it does not fill shows.
 */
static void b67_ac_rx_take(struct b67_wl *wl, struct b67_ac_rx *rx,
			   struct sk_buff *skb, unsigned int len)
{
	struct device *dev = wl->core->dma_dev;
	dma_addr_t dma = rx->buf[rx->slot].dma;
	u8 *data = rx->buf[rx->slot].data;

	if (skb) {
		dma_sync_single_for_cpu(dev, dma, len, DMA_BIDIRECTIONAL);
		skb_put_data(skb, data, len);
	}
	memset(data, 0, sizeof(struct b67_ac_rxhdr));
	dma_sync_single_for_device(dev, dma, sizeof(struct b67_ac_rxhdr),
				   DMA_BIDIRECTIONAL);
	rx->slot = (rx->slot + 1) % B67_AC_RX_SLOTS;
}

static void b67_ac_rx_signal(const struct b67_ac_rxhdr *hdr,
			     struct ieee80211_rx_status *st)
{
	unsigned int i;

	/* Of an A-MPDU the last MPDU's are */
	if (!(le16_to_cpu(hdr->phy_status0) & B67_AC_RXPS0_VALID)) {
		st->flag |= RX_FLAG_NO_SIGNAL_VAL;
		return;
	}

	st->signal = S8_MIN;
	for (i = 0; i < ARRAY_SIZE(hdr->power); i++) {
		/*
		 * A core that did not receive, as on b43's AC cores. A few
		 * frames have more than 100 dBm for one core: inference, a
		 * value under -128.
		 */
		if (hdr->power[i] == S8_MIN || hdr->power[i] > 0)
			continue;
		st->chains |= BIT(i);
		st->chain_signal[i] = hdr->power[i];
		st->signal = max(st->signal, hdr->power[i]);
	}
	if (!st->chains)
		st->flag |= RX_FLAG_NO_SIGNAL_VAL;
}

static bool b67_ac_rx_fcs_ok(const u8 *mpdu, unsigned int len)
{
	return ~crc32_le(~0, mpdu, len - FCS_LEN) ==
	       get_unaligned_le32(mpdu + len - FCS_LEN);
}

/*
 * The rate by the PLCP header @plcp, or by that of the first MPDU of the
 * A-MPDU: the others have none. Those of one PPDU have the same time.
 */
static bool b67_ac_rx_rate(struct b67_ac_rx *rx, const struct b67_ac_rxhdr *hdr,
			   const u8 *plcp, unsigned int len,
			   struct ieee80211_rx_status *st)
{
	unsigned int kind = le16_to_cpu(hdr->phy_status0) & B67_AC_RXPS0_KIND;

	if (b67_plcp_ac(plcp, kind, len, st)) {
		memcpy(rx->plcp, plcp, B67_AC_RX_PLCP_LEN);
		rx->mac_time = hdr->mac_time;
		return true;
	}
	return rx->mac_time == hdr->mac_time &&
	       b67_plcp_ac(rx->plcp, kind, len, st);
}

static bool b67_ac_rx_is_piece(const struct b67_ac_rxhdr *hdr)
{
	return hdr->piece ||
	       le32_to_cpu(hdr->mac_status) & B67_AC_RXMS_AMSDU;
}

/*
 * The core takes an A-MSDU apart, as b43's AC cores: each subframe comes as a
 * piece with an RX header and a pad. The first one has the PLCP header and the
 * MPDU's header too, the last one the MIC, the FCS and the only full RX header.
 * Returns the whole MPDU under that header, or NULL without it.
 */
static struct sk_buff *b67_ac_rx_piece(struct b67_ac_rx *rx,
				       struct sk_buff *skb)
{
	const struct b67_ac_rxhdr *hdr = (const void *)skb->data;
	const u16 info = le16_to_cpu(hdr->phy_status0);
	const bool last = !hdr->piece;
	struct sk_buff *head = rx->amsdu;
	int need;

	if (!last && info & B67_AC_RXPC_FIRST) {
		dev_kfree_skb_any(head);
		rx->amsdu = skb;
		rx->pieces = 1;
		return NULL;
	}

	rx->amsdu = NULL;
	if (!head || skb->len < B67_AC_RX_OFFSET + B67_AC_RX_PAD ||
	    (!last && FIELD_GET(B67_AC_RXPC_NUM, info) != rx->pieces))
		goto drop;
	if (last)
		memcpy(head->data, skb->data, B67_AC_RX_OFFSET);
	skb_pull(skb, B67_AC_RX_OFFSET + B67_AC_RX_PAD);
	need = skb->len - skb_tailroom(head);
	if (need > 0 && pskb_expand_head(head, 0, need, GFP_ATOMIC))
		goto drop;
	skb_put_data(head, skb->data, skb->len);
	dev_kfree_skb_any(skb);
	if (last)
		return head;
	rx->amsdu = head;
	rx->pieces++;
	return NULL;

drop:
	dev_kfree_skb_any(head);
	dev_kfree_skb_any(skb);
	return NULL;
}

/* The frame in @skb, its RX header first, to mac80211 */
static void b67_ac_rx_frame(struct b67_wl *wl, struct b67_ac_rx *rx,
			    struct sk_buff *skb, u64 tsf)
{
	const struct b67_ac_rxhdr *hdr = (const void *)skb->data;
	u32 mac_status = le32_to_cpu(hdr->mac_status);
	unsigned int ofs = B67_AC_RX_OFFSET + B67_AC_RX_PLCP_LEN;
	struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);

	if (mac_status & B67_AC_RXMS_PAD)
		ofs += B67_AC_RX_PAD;
	if (skb->len < ofs + FCS_LEN) {
		dev_kfree_skb_any(skb);
		return;
	}

	memset(st, 0, sizeof(*st));
	st->band = NL80211_BAND_5GHZ;
	st->freq = ieee80211_channel_to_frequency(le16_to_cpu(hdr->chanspec) &
						  B67_CHANSPEC_CHAN,
						  NL80211_BAND_5GHZ);
	if (mac_status & B67_AC_RXMS_FCSERR)
		st->flag |= RX_FLAG_FAILED_FCS_CRC;
	/* Received in the 65 ms before @tsf */
	st->mactime = tsf - (u16)(tsf - le16_to_cpu(hdr->mac_time));
	st->flag |= RX_FLAG_MACTIME_START;
	b67_ac_rx_signal(hdr, st);
	if (!b67_ac_rx_rate(rx, hdr, skb->data + ofs - B67_AC_RX_PLCP_LEN,
			    skb->len - ofs, st)) {
		/* As b67_plcp_parse(): mac80211 shows no rate */
		st->encoding = RX_ENC_HE;
		st->nss = 1;
		/* Of these some are noise that the core did not flag */
		if (!b67_ac_rx_fcs_ok(skb->data + ofs, skb->len - ofs))
			st->flag |= RX_FLAG_FAILED_FCS_CRC;
	}

	skb_pull(skb, ofs);
	ieee80211_rx_napi(wl->hw, NULL, skb, &wl->rx_napi);
}

/*
 * At most @budget frames of the ring. A frame longer than a buffer goes on at
 * the start of the next ones.
 */
int b67_ac_rx_poll(struct b67_wl *wl, struct b67_ac_rx *rx, int budget)
{
	unsigned int ready, len, n;
	struct sk_buff *skb;
	int done = 0;
	u64 tsf;

	/* The core's descriptor, by the low bits of its address */
	ready = (b67_read32(wl, rx->mmio + B67_DMA64_RXSTATUS) - rx->base) %
		B67_AC_RING_SIZE / sizeof(*rx->ring);
	ready = (ready - rx->slot) % B67_AC_RX_SLOTS;
	if (!ready)
		return 0;
	b67_tsf_read(wl, &tsf);

	for (; ready && done < budget; done++) {
		const struct b67_ac_rxhdr *hdr =
			(const void *)rx->buf[rx->slot].data;

		dma_sync_single_for_cpu(wl->core->dma_dev,
					rx->buf[rx->slot].dma, sizeof(*hdr),
					DMA_BIDIRECTIONAL);
		len = le16_to_cpu(hdr->len);
		if (len < B67_AC_RX_LEN_MIN || len > B67_AC_RX_LEN_MAX) {
			dev_warn_ratelimited(&wl->core->dev,
					     "RX: a frame of %u bytes\n", len);
			b67_ac_rx_take(wl, rx, NULL, 0);
			ready--;
			continue;
		}
		len += B67_AC_RX_OFFSET;
		/* Its last buffers may still be to come */
		if (DIV_ROUND_UP(len, B67_AC_RX_BUF_SIZE) > ready)
			break;

		skb = napi_alloc_skb(&wl->rx_napi, len);
		for (; len; len -= n, ready--) {
			n = min(len, B67_AC_RX_BUF_SIZE);
			b67_ac_rx_take(wl, rx, skb, n);
		}
		if (skb && b67_ac_rx_is_piece((const void *)skb->data))
			skb = b67_ac_rx_piece(rx, skb);
		if (skb)
			b67_ac_rx_frame(wl, rx, skb, tsf);
	}
	b67_write32(wl, rx->mmio + B67_DMA64_RXINDEX, b67_ac_rx_last(rx));
	return done;
}

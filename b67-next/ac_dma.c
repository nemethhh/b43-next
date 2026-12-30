// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The frames of the BCM4366c0 (802.11 core rev 65), as its own firmware
 * moves them on b43-tools' dongle emulation (dongled.py --host, d11dma65.py):
 * docs/b67-4366c0.md, "Frames".
 *
 * A frame out takes a descriptor of its FIFO's transmit ring, for its buffer
 * (the 4-byte offload header, the 128-byte TX header, the MPDU), and one of
 * the FIFO's AQM ring that names that descriptor, the MPDU's length and the
 * TX header. Its TX status comes in XMITSTAT, two packages of four words,
 * with the frame ID of its TX header: the descriptor's index above bit 7,
 * the FIFO under it, as the firmware numbers them.
 *
 * A frame in fills one buffer of FIFO 0 (data) or FIFO 2 (management), the
 * firmware's classification: 48 bytes of RX header, two of padding in some
 * frames, the PLCP's 6 bytes, the MPDU and its FCS. The firmware splits FIFO 0's buffers between its own
 * memory and the host's; here they are whole, in the host's.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_dma.h"
#include "ac_key.h"
#include "b67.h"
#include "dma.h"
#include "lmac.h"
#include "plcp.h"
#include "rx.h"
#include "txrec.h"
#include "xmit.h"

#define B67_AC_DESCS		256	/* 4 KiB, inside an 8 KiB boundary */
#define B67_AC_RING_BYTES	(B67_AC_DESCS * sizeof(struct b67_dmadesc64))
#define B67_AC_RINGS		(2 * B67_LMAC_TX_FIFOS_MAX + \
				 B67_LMAC_RX_FIFOS_MAX)
#define B67_AC_RING_AQM(fifo)	(B67_LMAC_TX_FIFOS_MAX + (fifo))
#define B67_AC_RING_RX(fifo)	(2 * B67_LMAC_TX_FIFOS_MAX + (fifo))

/* The low bits of a descriptor's address in status 0 (RX) */
#define B67_AC_RXSTAT_CD	0x00001FFF

/*
 * Descriptor control bits 17 and 18, which the firmware sets in both the
 * transmit and the AQM descriptor of every frame; their meaning is not known
 */
#define B67_AC_DCTL0_CORE	0x00060000

/* An AQM descriptor: the transmit descriptor's address, low 16 bits */
#define B67_AC_AQM0_SOFPTR	0x0000FFFF
#define B67_AC_AQM0_EPOCH	BIT(16)		/* See b67_ac_tx_epoch() */
#define B67_AC_AQM0_NUMD	GENMASK(23, 20)	/* Transmit descriptors */
#define B67_AC_AQM0_FIFO	GENMASK(27, 24)
#define B67_AC_AQM1_LEN		0x00003FFF	/* The MPDU, without the FCS */
#define B67_AC_AQM1_LONG	0x00080000	/* The TX header's long format */

#define B67_AC_TXQS		(B67_AC_TX_GROUP + 1)

#define B67_AC_RX_FIFOS		0x5	/* 0 and 2 */
#define B67_AC_RX_BUF		4096
#define B67_AC_RX_POSTED	(B67_AC_DESCS - 1)
/*
 * The microcode's counts of the frames that FIFO 0 and FIFO 2 lost, as
 * brcmsmac's macstat rxf0ovfl. Measured: the second one rises when only
 * FIFO 2's engine is off.
 */
#define B67_AC_SH_RX0_LOST	0x013A
#define B67_AC_SH_RX2_LOST	0x013C
#define B67_AC_RX_DEAD_TICKS	3
#define B67_AC_RX_DEAD_LOST	8
#define B67_AC_RXHDR_LEN	48
#define B67_AC_RX_PAD		2
#define B67_AC_PLCP_LEN		6
#define B67_AC_RXH_PIECE	2	/* Not 0: not the last piece of an A-MSDU */
#define B67_AC_RXH_PHY0		4	/* In a piece, B67_AC_RXPC_* */
#define B67_AC_RXH_SUBBANDS	7	/* Of 20 MHz from the lowest, with a signal */
#define B67_AC_RXH_RSSI		9	/* A byte a core, in dBm */
#define B67_AC_RXH_STATUS1	16
#define B67_AC_RXH_STATUS2	18
#define B67_AC_RXH_TIME		20	/* The low half of the TSF */
#define B67_AC_RXH_CHAN		22	/* The microcode's, shared memory 0xa0 */
#define B67_AC_RX_CORES		4
#define  B67_AC_RXS1_FCSERR	0x0001
#define  B67_AC_RXS1_PAD	0x0004	/* Two bytes before the PLCP */
#define  B67_AC_RXS1_DEC	0x0008	/* Decrypted, or tried to */
#define  B67_AC_RXS1_DECERR	0x0010
#define  B67_AC_RXS1_KEY	0x07E0	/* The key's entry */
#define  B67_AC_RXS2_AMSDU	0x0001	/* The last piece of an A-MSDU */
#define  B67_AC_RXPC_FIRST	0x0002
#define  B67_AC_RXPC_PAD	0x0008	/* As B67_AC_RXS1_PAD */
#define  B67_AC_RXPC_NUM	0xff00
#define  B67_AC_PHY0_RSSI	0x0020	/* The RSSI and subband bytes are valid */
#define  B67_AC_PHY0_FTYPE	0x0003
#define   B67_AC_FTYPE_CCK	0
#define   B67_AC_FTYPE_OFDM	1
#define   B67_AC_FTYPE_HT	2
#define   B67_AC_FTYPE_VHT	3

#define B67_AC_TOE_LEN		4
#define B67_AC_TXH_LEN		124
#define B67_AC_SIFS		16	/* us, of 5 GHz */
#define B67_AC_ACK_LEN		14	/* With the FCS */
#define B67_AC_TOE_PASS		0x02
#define B67_AC_FID_FIFO		0x007F
#define B67_AC_FID_SLOT_SHIFT	7

/* A TX status: two packages of four words, as rev 130's (b67_txs_read()) */
#define B67_AC_TXS_VALID	0x00000001
#define B67_AC_TXS_MPDUS	GENMASK(14, 8)
#define B67_AC_TXS_ACKED	0x00008000
#define B67_AC_TXS_SSN		GENMASK(11, 0)	/* Of word 1 */
/* Of word 7: us at the FIFO's head, with all tries and the channel access */
#define B67_AC_TXS_TIME		GENMASK(15, 0)

/* MAC control, low and high */
#define B67_AC_TXC_AMPDU	0x0040	/* An MPDU of a block ack session */
#define B67_AC_TXC_IACK		0x0080	/* An ACK expected */
#define B67_AC_TXC_UNK_200	0x0200	/* In the firmware's management frames */
#define B67_AC_TXC_STMSDU	0x4000	/* An MSDU's first */
#define B67_AC_TXC_FIX_RATE	0x0002
#define B67_AC_TXC_SVHT		0x0004	/* A VHT frame: an A-MPDU of one */

/*
 * PHY TX control word 0 of a rate block, as b43's AC cores but with four RF
 * cores. The firmware's for a legacy rate at 20 MHz is 0x03c5.
 */
#define B67_AC_TXP0_OFDM	0x0001
#define B67_AC_TXP0_HT		0x0002
#define B67_AC_TXP0_VHT		0x0003
#define B67_AC_TXP0_NOT_SOUNDING	0x0004
#define B67_AC_TXP0_BFM		0x0008	/* Beamformed, as b43's AC cores */
#define B67_AC_TXP0_SHORT_PRE	0x0010	/* CCK's short preamble, as b43's */
#define B67_AC_TXP0_CORES	0x03C0
#define B67_AC_TXP0_CORES_01	0x00C0	/* Those of the lower half, at 160 MHz */
#define B67_AC_TXP0_BW		GENMASK(15, 14)	/* 0 20 MHz, 1 40, 2 80, 3 160 */
/* Word 2 of a VHT rate; of an HT one the MCS */
#define B67_AC_TXP2_MCS		GENMASK(3, 0)
#define B67_AC_TXP2_NSS		GENMASK(6, 4)	/* Streams - 1 */
#define B67_AC_FBW_INFO		0x0003
#define B67_AC_RTS_CTS		0x0020
#define B67_AC_RTS_BEAM		GENMASK(15, 12)	/* The beam slot, as b43's */
/* RTS/CTS control: an RTS before the frame, at an OFDM rate, as b43's AC */
#define  B67_AC_RTS_OFDM	0x0001
#define  B67_AC_RTS_USE_RTS	0x0004
#define  B67_AC_RTS_RATE	GENMASK(11, 8)	/* L-SIG's code of its rate */

struct b67_ac_rate_block {
	__le16 phy_ctl[3];
	u8 plcp[B67_AC_PLCP_LEN];
	__le16 fbw_info;
	__le16 tx_rate;			/* In 500 kb/s */
	__le16 rts_cts_ctl;
	__le16 bfm0;
} __packed;

/*
 * The long TX header the firmware writes after the offload header: the
 * frame's fields, 24 bytes of cache info as rev 40's, of which b67 has the
 * cipher and the key, then four rate blocks
 */
struct b67_ac_txh {
	__le16 tso_info;
	__le16 mac_ctl_lo;
	__le16 mac_ctl_hi;
	__le16 chanspec;
	u8 iv_offset;
	u8 pkt_cache_len;
	__le16 frame_len;		/* With the FCS */
	__le16 frame_id;
	__le16 seq;
	__le16 tstamp;
	__le16 tx_status;
	u8 cipher;			/* In bits 7:4, as in a key word */
	u8 key;				/* Its entry */
	u8 mpdu_max;			/* MPDUs of an A-MPDU, at the first rate */
	u8 mpdu_max_fb;			/* and at the others */
	__le16 ampdu_dur;		/* Its longest time, and the MPDU density */
	u8 ba_win;			/* The block ack window less one */
	u8 ampdu_len;			/* Its longest, log2 of the bytes */
	u8 unk_1c[16];
	struct b67_ac_rate_block rate[B67_AC_TX_RATES_MAX];
} __packed;

/*
 * The limits of an A-MPDU that the chip's own firmware has: 48 MPDUs, 5408 us.
 * The layout is b43's of the AC cores.
 */
#define B67_AC_AMPDU_MPDUS	48
#define B67_AC_AMPDU_DUR	GENMASK(15, 4)	/* In 16 us */
#define  B67_AC_AMPDU_DUR_MAX	0x152
#define B67_AC_AMPDU_DENSITY	GENMASK(3, 0)	/* Code of 802.11 */

/*
 * The longest time of a frame at a later rate block: that of an A-MPDU above.
 * The main PSM hangs (its watchdog) on a frame that takes longer at the block
 * it gets to. The time counts VHT's preamble with four streams (52 us) and a
 * symbol for the service and tail bits, and the MIC and the A-MPDU delimiter
 * that the MAC adds to the frame (12 bytes).
 */
#define B67_AC_RATE_US_MAX	(16 * B67_AC_AMPDU_DUR_MAX)
#define B67_AC_PREAMBLE_US	56
#define B67_AC_MAC_EXTRA	12

/*
 * What the last MPDU of a FIFO had, for the next one's epoch: the microcode
 * makes an A-MPDU only of MPDUs in a row with the same epoch
 */
struct b67_ac_run {
	bool ampdu;
	bool epoch;
	u8 addr[ETH_ALEN];
	u8 tid;
	u16 seq;
	struct b67_ac_rate_block rate;	/* The first */
};

static_assert(sizeof(struct b67_ac_txh) == B67_AC_TXH_LEN);
static_assert(B67_AC_TX_RING == B67_AC_DESCS - 1);

struct b67_ac_txq {
	struct sk_buff *skb[B67_AC_DESCS];
	dma_addr_t map[B67_AC_DESCS];
	unsigned int head;		/* The next slot to post */
	unsigned int tail;		/* The oldest without its TX status */
	unsigned int done;		/* Slots that the tail has left */
	unsigned int seen;		/* Of them, at the watchdog's last tick */
	unsigned int stuck;		/* Its ticks in a row with the same tail */
	struct b67_ac_run run;
};

struct b67_ac_rxq {
	struct sk_buff *skb[B67_AC_DESCS];
	dma_addr_t map[B67_AC_DESCS];
	unsigned int next;		/* The next slot the engine fills */
	unsigned int seen;		/* The engine's slot at the last check */
	unsigned int stood;		/* Checks since it moved */
	u16 lost;			/* The count of lost frames then */
	/* Of the last PLCP header with a rate, for the rest of its A-MPDU */
	u8 plcp[B67_AC_PLCP_LEN];
	u16 time;
	bool plcp_ok;
	struct sk_buff *amsdu;		/* Its first pieces, or none */
	u8 pieces;
};

/*
 * debugfs b67_txlog: the frames posted and the TX statuses read, in the text
 * of efw-monitor-dbg's EFM3 records, to compare with a trace of the chip's own
 * firmware. A frame keeps its offload and TX headers and its 802.11 header with
 * every address as 0, as the tracer's copy: no body, no key.
 */
#define B67_AC_LOG_MAX		65536	/* Records of the ring, at most */
#define B67_AC_LOG_HDR_MAX	36	/* QoS data with A4 and HTC */
#define B67_AC_LOG_COPY		(B67_AC_TOE_LEN + B67_AC_TXH_LEN + \
				 B67_AC_LOG_HDR_MAX)
#define B67_AC_LOG_BATCH	256	/* Records a read takes under the lock */
#define B67_AC_LOG_CTL_WRAPPER	0x0070	/* Control frame subtype 7 */

enum b67_ac_log_kind {
	B67_AC_LOG_TX,
	B67_AC_LOG_TXS,
	B67_AC_LOG_GAP,
};

/* Why a copy has no 802.11 header: efw-monitor-dbg's TXC_* */
enum b67_ac_log_copy {
	B67_AC_LOG_OK,
	B67_AC_LOG_FC = 3,		/* Not understood: the TX header only */
	B67_AC_LOG_SPLIT,		/* Not in the buffer: the TX header only */
};

struct b67_ac_log_rec {
	u64 ns;
	u8 kind;
	u8 fifo;
	u8 reason;			/* Of a frame, B67_AC_LOG_OK or not */
	u8 len;				/* Of a frame, the bytes copied */
	union {
		struct {
			u32 desc[2][4];	/* Transmit and AQM, as posted */
			u32 addr[2];	/* Their bus addresses, low 32 bits */
			u32 mpdu;	/* The bytes after the TX header */
			u32 fc_hdr;	/* Frame control | header length << 16 */
			/* Printed 16 at a time, as the tracer: 0 after them */
			u8 bytes[ALIGN(B67_AC_LOG_COPY, 16)];
		} tx;
		u32 txs[8];
		u32 dropped;
	};
};

/* A ring that never overwrites: records that find it full are counted */
struct b67_ac_log {
	spinlock_t lock;
	struct b67_ac_log_rec *recs;	/* None while off */
	unsigned int max;
	unsigned int first;
	unsigned int n;
	unsigned int dropped;		/* Since the last record kept */
};

struct b67_ac_dma {
	struct b67_wl *wl;
	struct device *dev;
	struct b67_dmadesc64 *ring[B67_AC_RINGS];
	dma_addr_t ring_dma[B67_AC_RINGS];
	u32 ext;			/* The PCIe address extension */
	spinlock_t lock;		/* The transmit queues and INDQSEL */
	struct b67_ac_txq txq[B67_AC_TXQS];
	unsigned long unrung;		/* FIFOs with frames before their kick */
	struct b67_ac_rxq rxq[B67_LMAC_RX_FIFOS_MAX];
	struct net_device *napi_dev;
	struct napi_struct napi;	/* Only for GRO */
	struct b67_ac_log log;
};

static u64 b67_ac_bus(struct b67_ac_dma *d, dma_addr_t a)
{
	return a | (u64)d->ext << 32;
}

static u64 b67_ac_desc_bus(struct b67_ac_dma *d, unsigned int ring,
			   unsigned int i)
{
	return b67_ac_bus(d, d->ring_dma[ring] +
			  i * sizeof(struct b67_dmadesc64));
}

static void b67_ac_desc(struct b67_ac_dma *d, struct b67_dmadesc64 *desc,
			unsigned int i, u32 ctl0, u32 ctl1, dma_addr_t buf)
{
	u64 bus = b67_ac_bus(d, buf);

	if (i == B67_AC_DESCS - 1)
		ctl0 |= B67_DMA64_DCTL0_DTABLEEND;
	desc->address_low = cpu_to_le32(lower_32_bits(bus));
	desc->address_high = cpu_to_le32(upper_32_bits(bus));
	desc->control1 = cpu_to_le32(ctl1);
	dma_wmb();
	desc->control0 = cpu_to_le32(ctl0);
}

/* A mapped buffer to slot @i of the ring */
static void b67_ac_rx_post(struct b67_ac_dma *d, unsigned int fifo,
			   unsigned int i, struct sk_buff *skb, dma_addr_t map)
{
	struct b67_ac_rxq *q = &d->rxq[fifo];

	q->skb[i] = skb;
	q->map[i] = map;
	b67_ac_desc(d, &d->ring[B67_AC_RING_RX(fifo)][i], i, 0, B67_AC_RX_BUF,
		    map);
}

/*
 * The frame's length, which the chip writes: 0 tells a buffer that it did not
 * touch, as b43_poison_rx_buffer(). Else an old frame could be taken from it.
 */
static void b67_ac_rx_poison(struct sk_buff *skb)
{
	put_unaligned_le16(0, skb->data);
}

static int b67_ac_rx_refill(struct b67_ac_dma *d, unsigned int fifo,
			    unsigned int i)
{
	struct sk_buff *skb = dev_alloc_skb(B67_AC_RX_BUF);
	dma_addr_t map;

	if (!skb)
		return -ENOMEM;
	b67_ac_rx_poison(skb);
	map = dma_map_single(d->dev, skb->data, B67_AC_RX_BUF, DMA_FROM_DEVICE);
	if (dma_mapping_error(d->dev, map)) {
		dev_kfree_skb_any(skb);
		return -ENOMEM;
	}
	b67_ac_rx_post(d, fifo, i, skb, map);
	return 0;
}

/* Not used: b67_ac_dma_rx() has the NAPI for GRO only and never schedules it */
static int b67_ac_rx_poll(struct napi_struct *napi, int budget)
{
	napi_complete(napi);
	return 0;
}

struct b67_ac_dma *b67_ac_dma_alloc(struct b67_wl *wl)
{
	struct b67_ac_dma *d;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return NULL;
	d->napi_dev = alloc_netdev_dummy(0);
	if (!d->napi_dev) {
		kfree(d);
		return NULL;
	}
	/* Without busy polling, which would schedule it */
	set_bit(NAPI_STATE_NO_BUSY_POLL, &d->napi.state);
	netif_napi_add(d->napi_dev, &d->napi, b67_ac_rx_poll);
	napi_enable(&d->napi);
	d->wl = wl;
	d->dev = wl->core->dma_dev;
	d->ext = bcmn_core_dma_translation(wl->core);
	/* Else b67_ac_dma_tx() has to copy frames to make room for them */
	wl->hw->extra_tx_headroom = B67_AC_TOE_LEN + B67_AC_TXH_LEN;
	spin_lock_init(&d->lock);
	spin_lock_init(&d->log.lock);
	return d;
}

void b67_ac_dma_free(struct b67_ac_dma *d)
{
	napi_disable(&d->napi);
	netif_napi_del(&d->napi);
	free_netdev(d->napi_dev);
	kvfree(d->log.recs);
	kfree(d);
}

static void b67_ac_rings_free(struct b67_ac_dma *d)
{
	unsigned int i;

	for (i = 0; i < B67_AC_RINGS; i++) {
		if (d->ring[i])
			dma_free_coherent(d->dev, B67_AC_RING_BYTES, d->ring[i],
					  d->ring_dma[i]);
		d->ring[i] = NULL;
	}
}

/*
 * Every engine's ring, empty, and the receive FIFOs' buffers posted: their
 * addresses for b67_lmac_up(), which programs the engines
 */
int b67_ac_dma_start(struct b67_ac_dma *d, struct b67_lmac_rings *rings)
{
	unsigned int i, f;
	int err;

	for (i = 0; i < B67_AC_RINGS; i++) {
		d->ring[i] = dma_alloc_coherent(d->dev, B67_AC_RING_BYTES,
						&d->ring_dma[i], GFP_KERNEL);
		if (!d->ring[i]) {
			b67_ac_rings_free(d);
			return -ENOMEM;
		}
	}
	memset(d->txq, 0, sizeof(d->txq));
	d->unrung = 0;
	memset(d->rxq, 0, sizeof(d->rxq));
	for (i = 0; i < B67_LMAC_TX_FIFOS_MAX; i++) {
		rings->tx[i] = b67_ac_desc_bus(d, i, 0);
		rings->aqm[i] = b67_ac_desc_bus(d, B67_AC_RING_AQM(i), 0);
	}
	for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++) {
		unsigned int n = B67_AC_RX_FIFOS & BIT(f) ? B67_AC_RX_POSTED : 0;

		for (i = 0; i < n; i++) {
			err = b67_ac_rx_refill(d, f, i);
			if (err) {
				b67_ac_dma_stop(d);
				return err;
			}
		}
		rings->rx[f] = b67_ac_desc_bus(d, B67_AC_RING_RX(f), 0);
		rings->rx_last[f] = b67_ac_desc_bus(d, B67_AC_RING_RX(f), n);
	}
	return 0;
}

/*
 * The buffers given back. After the core's reset, as b67_lmac_stop() leaves
 * receive FIFO 2's engine on; so no register access here.
 */
void b67_ac_dma_stop(struct b67_ac_dma *d)
{
	unsigned int f, i;

	for (f = 0; f < B67_AC_TXQS; f++) {
		struct b67_ac_txq *q = &d->txq[f];

		for (i = 0; i < B67_AC_DESCS; i++) {
			if (!q->skb[i])
				continue;
			dma_unmap_single(d->dev, q->map[i], q->skb[i]->len,
					 DMA_TO_DEVICE);
			/* mac80211 gives the airtime back by the MAC header */
			skb_pull(q->skb[i], B67_AC_TOE_LEN + B67_AC_TXH_LEN);
			ieee80211_free_txskb(d->wl->hw, q->skb[i]);
			q->skb[i] = NULL;
		}
	}
	for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++) {
		struct b67_ac_rxq *q = &d->rxq[f];

		dev_kfree_skb_any(q->amsdu);
		q->amsdu = NULL;
		for (i = 0; i < B67_AC_DESCS; i++) {
			if (!q->skb[i])
				continue;
			dma_unmap_single(d->dev, q->map[i], B67_AC_RX_BUF,
					 DMA_FROM_DEVICE);
			dev_kfree_skb_any(q->skb[i]);
			q->skb[i] = NULL;
		}
	}
	b67_ac_rings_free(d);
}

/* The code of an OFDM rate in L-SIG, as b43 */
static u8 b67_ac_lsig_rate(u16 rate500k)
{
	static const u8 code[] = {
		[12] = 0xB, [18] = 0xF, [24] = 0xA, [36] = 0xE,
		[48] = 0x9, [72] = 0xD, [96] = 0x8, [108] = 0xC,
	};

	return rate500k < ARRAY_SIZE(code) && code[rate500k] ?
	       code[rate500k] : 0xB;
}

/* OFDM's L-SIG: the rate's code, the length with the FCS */
static void b67_ac_lsig(u8 *plcp, u16 rate500k, u16 octets)
{
	u32 v = b67_ac_lsig_rate(rate500k) | (octets & 0x0FFF) << 5;

	memset(plcp, 0, B67_AC_PLCP_LEN);
	put_unaligned_le24(v, plcp);
}

/* mac80211's queue to the FIFO: VO, VI, BE, BK are FIFOs 3 to 0 */
static unsigned int b67_ac_fifo(struct sk_buff *skb)
{
	return B67_AC_TX_FIFOS - 1 -
	       min_t(u16, skb_get_queue_mapping(skb), B67_AC_TX_FIFOS - 1);
}

static bool b67_ac_tx_rate_ok(const struct ieee80211_tx_rate *r)
{
	if (r->idx < 0)
		return false;
	if (r->flags & IEEE80211_TX_RC_VHT_MCS)
		return ieee80211_rate_get_vht_mcs(r) < B67_PHY_AC_MCS &&
		       ieee80211_rate_get_vht_nss(r) <= B67_PHY_AC_CORES;
	if (r->flags & IEEE80211_TX_RC_MCS)
		return r->idx < 8 * B67_PHY_AC_CORES;
	return r->idx < B67_PHY_AC_OFDM_RATES;
}

/* The width of a frame at @r, 0 20 MHz, 1 40, 2 80, 3 160, in the channel's */
static unsigned int b67_ac_tx_rate_bw(const struct b67_wl *wl,
				      const struct ieee80211_tx_rate *r)
{
	unsigned int bw = 0;

	/* First: b67_ac_tx_rates_160() leaves the flag of 80 MHz on */
	if (r->flags & IEEE80211_TX_RC_160_MHZ_WIDTH)
		bw = 3;
	else if (r->flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
		bw = 2;
	else if (r->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
		bw = 1;
	return min(bw, b67_chanspec_bw(wl->chanspec));
}

static const u8 b67_ac_rate_bws[B67_PHY_AC_BWS] = {
	RATE_INFO_BW_20, RATE_INFO_BW_40, RATE_INFO_BW_80, RATE_INFO_BW_160,
};

/*
 * minstrel_ht has no rates of 160 MHz. So its rates of 80 MHz go to the AP at
 * 160 where that is allowed: it learns what they carry there. The TX status
 * gives them back as rates of 80 MHz.
 */
static void b67_ac_tx_rates_160(struct b67_wl *wl,
				const struct ieee80211_sta *sta,
				struct ieee80211_tx_info *info)
{
	const bool w160 = sta && b67_ac_tx_160(wl) &&
			  sta->deflink.bandwidth == IEEE80211_STA_RX_BW_160;
	struct ieee80211_tx_rate *r = info->control.rates;
	unsigned int i;

	for (i = 0; i < IEEE80211_TX_MAX_RATES && r[i].idx >= 0; i++) {
		/* Also of a frame that is sent again */
		r[i].flags &= ~IEEE80211_TX_RC_160_MHZ_WIDTH;
		if (w160 && r[i].flags & IEEE80211_TX_RC_VHT_MCS &&
		    r[i].flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
			r[i].flags |= IEEE80211_TX_RC_160_MHZ_WIDTH;
	}
}

/*
 * A rate of the band's legacy ones, @idx from 0 on: on 2.4 GHz CCK's 1, 2,
 * 5.5 and 11 Mbit/s first, then OFDM's 6 to 54. A CCK frame has frame type 0
 * and the PLCP header of 802.11b, as the microcode's own CCK frames
 * (B67_SHM_SH_BEACPHYCTL_AC on 2.4 GHz, trace A); no power offset.
 */
static void b67_ac_rate_legacy(struct b67_wl *wl, struct b67_ac_rate_block *r,
			       const struct ieee80211_tx_rate *rate,
			       unsigned int len)
{
	static const u16 cck[] = {
		B67_CCK_RATE_1MB, B67_CCK_RATE_2MB, B67_CCK_RATE_5MB,
		B67_CCK_RATE_11MB,
	};
	unsigned int idx = rate->idx;
	const bool g = b67_chanspec_2g(wl->chanspec);
	const u16 r500k = wl->hw->wiphy->bands[g ? NL80211_BAND_2GHZ :
					       NL80211_BAND_5GHZ]->bitrates[idx].bitrate / 5;

	r->tx_rate = cpu_to_le16(r500k);
	if (g && idx < ARRAY_SIZE(cck)) {
		put_unaligned_le32(b67_plcp_legacy(len, cck[idx]), r->plcp);
		if (rate->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE)
			r->phy_ctl[0] = cpu_to_le16(B67_AC_TXP0_SHORT_PRE);
		return;
	}
	if (g)
		idx -= ARRAY_SIZE(cck);
	r->phy_ctl[0] = cpu_to_le16(B67_AC_TXP0_OFDM);
	r->phy_ctl[1] = cpu_to_le16(wl->ac.rate_po[idx]);
	b67_ac_lsig(r->plcp, r500k, len);
}

/* The PLCP header is the HT-SIG without its CRC and tail */
static void b67_ac_rate_ht(struct b67_wl *wl, struct b67_ac_rate_block *r,
			   const struct ieee80211_tx_rate *rate, bool ldpc,
			   unsigned int len)
{
	const unsigned int bw = b67_ac_tx_rate_bw(wl, rate);
	struct rate_info ri = {
		.flags = RATE_INFO_FLAGS_MCS,
		.mcs = rate->idx,
		.bw = b67_ac_rate_bws[bw],
	};
	u64 sig = B67_HT_SMOOTHING | B67_HT_NOT_SOUNDING | B67_HT_RESERVED |
		  FIELD_PREP(B67_HT_MCS, rate->idx) |
		  FIELD_PREP(B67_HT_LENGTH, len);

	if (bw)
		sig |= B67_HT_BW_40;
	if (ldpc)
		sig |= B67_HT_LDPC;
	if (rate->flags & IEEE80211_TX_RC_SHORT_GI) {
		sig |= B67_HT_SHORT_GI;
		ri.flags |= RATE_INFO_FLAGS_SHORT_GI;
	}
	r->phy_ctl[0] = cpu_to_le16(B67_AC_TXP0_HT |
				    FIELD_PREP(B67_AC_TXP0_BW, bw));
	r->phy_ctl[1] = cpu_to_le16(wl->ac.mcs_po[bw][rate->idx % 8]);
	r->phy_ctl[2] = cpu_to_le16(rate->idx);
	put_unaligned_le32(lower_32_bits(sig), r->plcp);
	put_unaligned_le16(upper_32_bits(sig), r->plcp + 4);
	r->tx_rate = cpu_to_le16(cfg80211_calculate_bitrate(&ri) / 5);
}

/* VHT-SIG-A of a PPDU of an AP, group 63, also without its CRC and tail */
static void b67_ac_rate_vht(struct b67_wl *wl, struct b67_ac_rate_block *r,
			    const struct ieee80211_tx_rate *rate, bool ldpc)
{
	const unsigned int bw = b67_ac_tx_rate_bw(wl, rate);
	const unsigned int mcs = ieee80211_rate_get_vht_mcs(rate);
	const unsigned int nss = ieee80211_rate_get_vht_nss(rate);
	struct rate_info ri = {
		.flags = RATE_INFO_FLAGS_VHT_MCS,
		.mcs = mcs,
		.nss = nss,
		.bw = b67_ac_rate_bws[bw],
	};
	u64 sig = B67_VHT_RESERVED1 | B67_VHT_RESERVED2 | B67_VHT_RESERVED3 |
		  FIELD_PREP(B67_VHT_BW, bw) | FIELD_PREP(B67_VHT_GROUP, 63) |
		  FIELD_PREP(B67_VHT_NSTS, nss - 1) |
		  FIELD_PREP(B67_VHT_MCS, mcs);

	if (ldpc)
		sig |= B67_VHT_LDPC;
	if (rate->flags & IEEE80211_TX_RC_SHORT_GI) {
		sig |= B67_VHT_SHORT_GI;
		ri.flags |= RATE_INFO_FLAGS_SHORT_GI;
	}
	r->phy_ctl[0] = cpu_to_le16(B67_AC_TXP0_VHT |
				    FIELD_PREP(B67_AC_TXP0_BW, bw));
	r->phy_ctl[1] = cpu_to_le16(wl->ac.mcs_po[bw][mcs]);
	r->phy_ctl[2] = cpu_to_le16(FIELD_PREP(B67_AC_TXP2_MCS, mcs) |
				    FIELD_PREP(B67_AC_TXP2_NSS, nss - 1));
	put_unaligned_le32(lower_32_bits(sig), r->plcp);
	put_unaligned_le16(upper_32_bits(sig), r->plcp + 4);
	r->tx_rate = cpu_to_le16(cfg80211_calculate_bitrate(&ri) / 5);
}

/*
 * The rate of the ACK after a frame at @r, and of the RTS before it: the
 * highest basic rate not above the legacy rate of the same modulation
 */
static struct ieee80211_rate *
b67_ac_tx_basic_rate(struct b67_wl *wl, const struct ieee80211_tx_info *info,
		     const struct ieee80211_tx_rate *r)
{
	static const u8 legacy[B67_PHY_AC_MCS] = { 0, 2, 3, 4, 5, 6, 7, 7, 7, 7 };
	const struct ieee80211_vif *vif = info->control.vif;
	unsigned int idx = r->idx;
	unsigned long basic;

	if (r->flags & IEEE80211_TX_RC_VHT_MCS)
		idx = legacy[ieee80211_rate_get_vht_mcs(r)];
	else if (r->flags & IEEE80211_TX_RC_MCS)
		idx = legacy[r->idx % 8];
	basic = vif ? vif->bss_conf.basic_rates & GENMASK(idx, 0) : 0;
	return &wl->hw->wiphy->bands[info->band]->bitrates[basic ? __fls(basic) : 0];
}

/* The spatial streams of @r */
static unsigned int b67_ac_rate_nss(const struct ieee80211_tx_rate *r)
{
	if (r->flags & IEEE80211_TX_RC_VHT_MCS)
		return ieee80211_rate_get_vht_nss(r);
	if (r->flags & IEEE80211_TX_RC_MCS)
		return r->idx / 8 + 1;
	return 1;
}

/* An RTS before the frame, at @rts */
static __le16 b67_ac_rts_ctl(const struct ieee80211_rate *rts)
{
	return cpu_to_le16(B67_AC_RTS_OFDM | B67_AC_RTS_USE_RTS |
			   FIELD_PREP(B67_AC_RTS_RATE,
				      b67_ac_lsig_rate(rts->bitrate / 5)));
}

/* Whether a frame of @len bytes with its FCS fits B67_AC_RATE_US_MAX at @r */
static bool b67_ac_rate_fits(const struct b67_ac_rate_block *r,
			     unsigned int len)
{
	/* tx_rate is in 500 kbit/s: half a bit a microsecond */
	return B67_AC_PREAMBLE_US +
	       DIV_ROUND_UP(16 * (len + B67_AC_MAC_EXTRA),
			    le16_to_cpu(r->tx_rate)) <= B67_AC_RATE_US_MAX;
}

static bool b67_ac_rate_is_mcs(const struct ieee80211_tx_rate *rate)
{
	return rate->flags & (IEEE80211_TX_RC_VHT_MCS | IEEE80211_TX_RC_MCS);
}

static void b67_ac_rate(struct b67_wl *wl, struct b67_ac_rate_block *r,
			const struct ieee80211_tx_rate *rate, bool ldpc,
			unsigned int len)
{
	if (rate->flags & IEEE80211_TX_RC_VHT_MCS)
		b67_ac_rate_vht(wl, r, rate, ldpc);
	else if (rate->flags & IEEE80211_TX_RC_MCS)
		b67_ac_rate_ht(wl, r, rate, ldpc, len);
	else
		b67_ac_rate_legacy(wl, r, rate, len);
}

/*
 * The microcode tries the rates in order, and mac80211's count of each is not
 * its: it goes on to the next one after the tries of B67_SHM_SH_SFFBLIM and
 * _LFFBLIM, up to the limits in B67_SHM_SC_SRLIMIT and _LRLIMIT. Those after
 * one that it does not take are cut from the frame, for its status. So are a
 * later rate that is too slow for the frame and those after it. The first one
 * gets a higher MCS instead.
 */
static void b67_ac_txh_rates(struct b67_wl *wl, struct b67_ac_txh *h,
			     const struct ieee80211_sta *sta,
			     struct ieee80211_tx_info *info, unsigned int len)
{
	const bool dyn_smps = sta &&
			      sta->deflink.smps_mode == IEEE80211_SMPS_DYNAMIC;
	const bool ldpc = info->flags & IEEE80211_TX_CTL_LDPC;
	struct ieee80211_tx_rate *rates = info->control.rates;
	const bool vht = rates[0].flags & IEEE80211_TX_RC_VHT_MCS;
	const struct ieee80211_rate *rts;
	unsigned int i, bw;

	for (i = 0; i < B67_AC_TX_RATES_MAX && b67_ac_tx_rate_ok(&rates[i]); i++) {
		struct b67_ac_rate_block *r = &h->rate[i];

		/* SVHT is of all the rates */
		if (vht && !(rates[i].flags & IEEE80211_TX_RC_VHT_MCS))
			break;
		b67_ac_rate(wl, r, &rates[i], ldpc, len);
		/* An A-MSDU made for a fast rate and sent again at a slow one */
		while (!i && b67_ac_rate_is_mcs(&rates[0]) &&
		       !b67_ac_rate_fits(r, len) && rates[0].idx % 8 < 7) {
			rates[0].idx++;
			memset(r, 0, sizeof(*r));
			b67_ac_rate(wl, r, &rates[0], ldpc, len);
		}
		if (i && !b67_ac_rate_fits(r, len)) {
			memset(r, 0, sizeof(*r));
			break;
		}
		bw = FIELD_GET(B67_AC_TXP0_BW, le16_to_cpu(r->phy_ctl[0]));
		/*
		 * At 160 MHz a narrower frame is in the lower half, where RF
		 * cores 2 and 3 are not. The firmware does so for VHT frames,
		 * but not for legacy ones (trace T1).
		 */
		r->phy_ctl[0] |= cpu_to_le16(B67_AC_TXP0_NOT_SOUNDING |
					     (bw < 3 && b67_phy_ac_160(wl->chanspec) ?
					      B67_AC_TXP0_CORES_01 :
					      B67_AC_TXP0_CORES));
		/* The primary channel in the frame's width, as b43's AC cores */
		r->phy_ctl[1] |= cpu_to_le16(FIELD_GET(B67_CHANSPEC_SB,
						       wl->chanspec) >> bw);
		r->fbw_info = cpu_to_le16(B67_AC_FBW_INFO);
		/*
		 * mac80211 has its threshold in use_rts alone for an MCS. A
		 * station in dynamic SM power save turns on its other chains
		 * at an RTS (802.11-2020 11.2.6); minstrel_ht's probes ask none.
		 * Before each 160 MHz frame the firmware sends one (trace T1).
		 */
		if (info->control.use_rts || bw == 3 ||
		    rates[i].flags & IEEE80211_TX_RC_USE_RTS_CTS ||
		    (dyn_smps && b67_ac_rate_nss(&rates[i]) > 1)) {
			rts = b67_ac_tx_basic_rate(wl, info, &rates[i]);
			r->rts_cts_ctl = b67_ac_rts_ctl(rts);
		}
	}
	/* Inference: it marks the last block. On each, most MPDUs are lost */
	if (i)
		h->rate[i - 1].rts_cts_ctl |= cpu_to_le16(B67_AC_RTS_CTS);
	if (i < IEEE80211_TX_MAX_RATES)
		rates[i].idx = -1;
	/* All the tries at the one rate: without it, 3 */
	if (i == 1)
		h->mac_ctl_hi |= cpu_to_le16(B67_AC_TXC_FIX_RATE);
	/* The frame as an A-MPDU of one, as VHT has no others */
	if (vht)
		h->mac_ctl_hi |= cpu_to_le16(B67_AC_TXC_SVHT);
}

/*
 * The VHT rates of a frame to a beamformee, as the firmware with txbf 1,
 * but only those at the station's full width in the channel. The microcode
 * sounds the station only with such frames, at the frame's width (the report
 * in PHY 0x0440). After a sounding at 20 or 40 MHz on an 80 MHz channel, the
 * 80 MHz frames failed until the next sounding at 80 MHz.
 */
static void b67_ac_txh_bfm(struct b67_wl *wl, struct b67_ac_txh *h,
			   const struct ieee80211_sta *sta, unsigned int slot)
{
	const unsigned int bw = min_t(unsigned int,
				      b67_chanspec_bw(wl->chanspec),
				      READ_ONCE(sta->deflink.bandwidth));
	unsigned int i;
	u16 phy0;

	/* No trace has a beam at 160 MHz, where a half has two RF cores */
	if (b67_phy_ac_160(wl->chanspec))
		return;
	for (i = 0; i < B67_AC_TX_RATES_MAX; i++) {
		phy0 = le16_to_cpu(h->rate[i].phy_ctl[0]);
		if ((phy0 & B67_AC_TXP0_VHT) == B67_AC_TXP0_VHT &&
		    FIELD_GET(B67_AC_TXP0_BW, phy0) == bw) {
			h->rate[i].phy_ctl[0] |= cpu_to_le16(B67_AC_TXP0_BFM);
			h->rate[i].rts_cts_ctl |=
				cpu_to_le16(FIELD_PREP(B67_AC_RTS_BEAM, slot));
		}
	}
}

/*
 * The Duration field of a frame at an MCS, which mac80211 leaves 0: of the
 * ACK after the last rate, as the chip's own firmware has it
 */
static void b67_ac_tx_duration(struct b67_wl *wl, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_tx_rate *r = info->control.rates;
	struct ieee80211_hdr *hdr = (void *)skb->data;
	__le16 us;

	while (r < &info->control.rates[IEEE80211_TX_MAX_RATES - 1] &&
	       r[1].idx >= 0)
		r++;
	if (!(r->flags & (IEEE80211_TX_RC_MCS | IEEE80211_TX_RC_VHT_MCS)))
		return;
	us = ieee80211_generic_frame_duration(wl->hw, info->control.vif,
					      info->band, B67_AC_ACK_LEN,
					      b67_ac_tx_basic_rate(wl, info, r));
	hdr->duration_id = cpu_to_le16(B67_AC_SIFS + le16_to_cpu(us));
}

/* Of an MPDU in a block ack session with the window @win */
static void b67_ac_txh_ampdu(struct b67_ac_txh *h,
			     const struct ieee80211_sta *sta, u8 win)
{
	const struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	unsigned int factor = ht->ampdu_factor;
	u8 density;

	if (vht->vht_supported)
		factor = (vht->cap &
			  IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK) >>
			 IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT;
	h->mac_ctl_lo |= cpu_to_le16(B67_AC_TXC_AMPDU);
	h->mac_ctl_hi &= cpu_to_le16(~B67_AC_TXC_SVHT);
	h->mpdu_max = min(win, B67_AC_AMPDU_MPDUS);
	h->mpdu_max_fb = h->mpdu_max;
	/* With less than 4 us, long A-MPDUs of short frames underflow */
	density = max_t(u8, ht->ampdu_density, IEEE80211_HT_MPDU_DENSITY_4);
	h->ampdu_dur = cpu_to_le16(FIELD_PREP(B67_AC_AMPDU_DUR,
					      B67_AC_AMPDU_DUR_MAX) |
				   FIELD_PREP(B67_AC_AMPDU_DENSITY, density));
	h->ba_win = win - 1;
	h->ampdu_len = IEEE80211_HT_MAX_AMPDU_FACTOR + factor;
}

/* Whether two MPDUs have the same first rate. The length in HT-SIG may differ */
static bool b67_ac_rate_same(const struct b67_ac_rate_block *a,
			     const struct b67_ac_rate_block *b)
{
	const bool vht = (le16_to_cpu(a->phy_ctl[0]) & B67_AC_TXP0_VHT) ==
			 B67_AC_TXP0_VHT;

	return !memcmp(a->phy_ctl, b->phy_ctl, sizeof(a->phy_ctl)) &&
	       a->plcp[0] == b->plcp[0] && a->plcp[3] == b->plcp[3] &&
	       (!vht || !memcmp(a->plcp, b->plcp, sizeof(a->plcp)));
}

/*
 * Another epoch where the MPDU cannot be in an A-MPDU with the one before it.
 * From its finished TX header: b67_ac_txh_rates() may change the first rate.
 */
static bool b67_ac_tx_epoch(struct b67_ac_run *run, struct sk_buff *skb,
			    bool ampdu)
{
	const struct b67_ac_txh *h = (void *)(skb->data + B67_AC_TOE_LEN);
	struct ieee80211_hdr *hdr = (void *)(h + 1);
	const u16 seq = IEEE80211_SEQ_TO_SN(le16_to_cpu(hdr->seq_ctrl));
	const u8 tid = ampdu ? ieee80211_get_tid(hdr) : 0;

	if (!ampdu || !run->ampdu || tid != run->tid ||
	    seq != ieee80211_sn_inc(run->seq) ||
	    !ether_addr_equal(hdr->addr1, run->addr) ||
	    !b67_ac_rate_same(&h->rate[0], &run->rate))
		run->epoch = !run->epoch;
	run->ampdu = ampdu;
	run->tid = tid;
	run->seq = seq;
	run->rate = h->rate[0];
	ether_addr_copy(run->addr, hdr->addr1);
	return run->epoch;
}

static void b67_ac_txh_fill(struct b67_ac_dma *d,
			    const struct ieee80211_sta *sta,
			    struct sk_buff *skb, u16 frame_id, u8 win)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)skb->data;
	const struct ieee80211_key_conf *key = info->control.hw_key;
	unsigned int mpdu = skb->len;
	struct b67_ac_txh *h;
	u16 macl = B67_AC_TXC_STMSDU;
	u8 *toe, beam;

	if (!(info->flags & IEEE80211_TX_CTL_NO_ACK)) {
		macl |= B67_AC_TXC_IACK;
		b67_ac_tx_duration(d->wl, skb);
	}
	if (ieee80211_is_mgmt(hdr->frame_control))
		macl |= B67_AC_TXC_UNK_200;

	h = skb_push(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->mac_ctl_lo = cpu_to_le16(macl);
	h->chanspec = cpu_to_le16(d->wl->chanspec);
	h->iv_offset = ieee80211_hdrlen(hdr->frame_control);
	h->frame_len = cpu_to_le16(mpdu + FCS_LEN);
	h->frame_id = cpu_to_le16(frame_id);
	if (key) {
		h->cipher = B67_KEYW_ALGO_CCMP << 4;
		h->key = key->hw_key_idx;
	}
	if (!ieee80211_is_ctl(hdr->frame_control))
		h->seq = hdr->seq_ctrl;
	b67_ac_txh_rates(d->wl, h, sta, info, mpdu + FCS_LEN);
	beam = sta ? READ_ONCE(((const struct b67_ac_sta *)sta->drv_priv)->beam) : 0;
	if (beam)
		b67_ac_txh_bfm(d->wl, h, sta, beam - 1);
	if (win)
		b67_ac_txh_ampdu(h, sta, win);

	toe = skb_push(skb, B67_AC_TOE_LEN);
	memset(toe, 0, B67_AC_TOE_LEN);
	toe[0] = B67_AC_TOE_PASS;
}

static unsigned int b67_ac_txq_len(const struct b67_ac_txq *q)
{
	return (q->head - q->tail) % B67_AC_DESCS;
}

/* A new record of the log, with its lock held; NULL if off or full */
static struct b67_ac_log_rec *b67_ac_log_rec(struct b67_ac_log *l, u8 kind,
					     u8 fifo)
{
	struct b67_ac_log_rec *r;

	if (!l->recs)
		return NULL;
	/* The drops go where they were, before the next record kept */
	if (l->dropped && l->n + 1 < l->max) {
		r = &l->recs[(l->first + l->n++) % l->max];
		r->kind = B67_AC_LOG_GAP;
		r->dropped = l->dropped;
		l->dropped = 0;
	}
	if (l->dropped || l->n == l->max) {
		l->dropped++;
		return NULL;
	}
	r = &l->recs[(l->first + l->n++) % l->max];
	r->ns = ktime_get_ns();
	r->kind = kind;
	r->fifo = fifo;
	return r;
}

/*
 * The length of the 802.11 header with frame control @fc, and the end of its
 * addresses @aend and its fourth address @a4 (or 0), as efw-monitor-dbg's
 * frame copy has them (802.11-2020 9.3). 0 if not understood.
 */
static unsigned int b67_ac_log_hdrlen(u16 fc, unsigned int *aend,
				      unsigned int *a4)
{
	const u16 ds = IEEE80211_FCTL_TODS | IEEE80211_FCTL_FROMDS;
	const u16 stype = fc & IEEE80211_FCTL_STYPE;
	unsigned int len = 24;

	*a4 = 0;
	*aend = 22;
	if (fc & IEEE80211_FCTL_VERS)
		return 0;
	switch (fc & IEEE80211_FCTL_FTYPE) {
	case IEEE80211_FTYPE_MGMT:
		if (fc & IEEE80211_FCTL_ORDER)
			len += 4;
		return len;
	case IEEE80211_FTYPE_DATA:
		if ((fc & ds) == ds) {
			*a4 = len;
			len += ETH_ALEN;
		}
		if (fc & IEEE80211_STYPE_QOS_DATA) {
			len += 2;
			if (fc & IEEE80211_FCTL_ORDER)
				len += 4;
		}
		return len;
	case IEEE80211_FTYPE_CTL:
		if (stype == B67_AC_LOG_CTL_WRAPPER)
			return 0;
		if (stype == IEEE80211_STYPE_CTS || stype == IEEE80211_STYPE_ACK) {
			*aend = 10;
			return 10;
		}
		*aend = 16;
		return stype == IEEE80211_STYPE_BACK_REQ ? 20 : 16;
	}
	return 0;
}

/*
 * Of the frame just posted in @slot of @fifo, with the queues' lock. Not
 * inline: the TX path stays as it was while the log is off.
 */
static noinline void b67_ac_log_tx(struct b67_ac_dma *d, unsigned int fifo,
				   unsigned int slot)
{
	const unsigned int txh = B67_AC_TOE_LEN + B67_AC_TXH_LEN;
	const struct sk_buff *skb = d->txq[fifo].skb[slot];
	const struct b67_dmadesc64 *desc[2] = {
		&d->ring[fifo][slot],
		&d->ring[B67_AC_RING_AQM(fifo)][slot],
	};
	unsigned int i, hdr, aend, a4;
	struct b67_ac_log_rec *r;
	u16 fc;

	spin_lock_bh(&d->log.lock);
	r = b67_ac_log_rec(&d->log, B67_AC_LOG_TX, fifo);
	if (!r)
		goto out;
	for (i = 0; i < 2; i++) {
		r->tx.desc[i][0] = le32_to_cpu(desc[i]->control0);
		r->tx.desc[i][1] = le32_to_cpu(desc[i]->control1);
		r->tx.desc[i][2] = le32_to_cpu(desc[i]->address_low);
		r->tx.desc[i][3] = le32_to_cpu(desc[i]->address_high);
	}
	r->tx.addr[0] = lower_32_bits(b67_ac_desc_bus(d, fifo, slot));
	r->tx.addr[1] = lower_32_bits(b67_ac_desc_bus(d, B67_AC_RING_AQM(fifo),
						      slot));
	r->tx.mpdu = skb->len - txh;
	r->tx.fc_hdr = 0;
	memset(r->tx.bytes, 0, sizeof(r->tx.bytes));

	r->reason = B67_AC_LOG_SPLIT;
	r->len = txh;
	if (skb->len >= txh + 2) {
		fc = get_unaligned_le16(skb->data + txh);
		hdr = b67_ac_log_hdrlen(fc, &aend, &a4);
		if (!hdr)
			r->reason = B67_AC_LOG_FC;
		else if (txh + hdr <= skb->len) {
			r->reason = B67_AC_LOG_OK;
			r->len = txh + hdr;
			r->tx.fc_hdr = fc | hdr << 16;
		}
	}
	memcpy(r->tx.bytes, skb->data, r->len);
	if (r->reason == B67_AC_LOG_OK) {
		memset(r->tx.bytes + txh + 4, 0, aend - 4);
		if (a4)
			memset(r->tx.bytes + txh + a4, 0, ETH_ALEN);
	}
out:
	spin_unlock_bh(&d->log.lock);
}

/* Of a TX status's eight words */
static noinline void b67_ac_log_txs(struct b67_ac_dma *d, const u32 *w)
{
	struct b67_ac_log_rec *r;

	spin_lock_bh(&d->log.lock);
	r = b67_ac_log_rec(&d->log, B67_AC_LOG_TXS, 0);
	if (r)
		memcpy(r->txs, w, sizeof(r->txs));
	spin_unlock_bh(&d->log.lock);
}

/* The engines of @fifo to its queue's head, through INDQSEL */
static void b67_ac_tx_kick(struct b67_ac_dma *d, unsigned int fifo)
{
	struct b67_wl *wl = d->wl;
	unsigned int head = d->txq[fifo].head;

	b67_write32(wl, B67_MMIO_INDQSEL, fifo);
	b67_write32(wl, B67_MMIO_XMT + B67_DMA64_TXINDEX,
		    lower_32_bits(b67_ac_desc_bus(d, fifo, head)));
	b67_write32(wl, B67_MMIO_AQM + B67_DMA64_TXINDEX,
		    lower_32_bits(b67_ac_desc_bus(d, B67_AC_RING_AQM(fifo),
						  head)));
}

/* After the last of the frames posted, with the lock */
static void __b67_ac_dma_kick(struct b67_ac_dma *d)
{
	unsigned int fifo;

	for_each_set_bit(fifo, &d->unrung, B67_AC_TXQS)
		b67_ac_tx_kick(d, fifo);
	d->unrung = 0;
}

/* At the end of a turn of frames posted with @more */
void b67_ac_dma_kick(struct b67_ac_dma *d)
{
	spin_lock_bh(&d->lock);
	__b67_ac_dma_kick(d);
	spin_unlock_bh(&d->lock);
}

/*
 * With the lock. __b67_ac_dma_kick() must follow before the lock's end, or
 * b67_ac_dma_kick(). After an error the frame stays the caller's.
 */
static int __b67_ac_dma_tx(struct b67_ac_dma *d, struct ieee80211_sta *sta,
			   struct sk_buff *skb, unsigned int fifo)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct b67_ac_txq *q = &d->txq[fifo];
	unsigned int mpdu = skb->len;
	unsigned int slot = q->head;
	dma_addr_t map;
	bool epoch;
	u8 win = 0;
	u64 data;

	if ((slot + 1) % B67_AC_DESCS == q->tail)
		return -ENOSPC;
	if (info->flags & IEEE80211_TX_CTL_AMPDU && sta) {
		const struct b67_ac_sta *s = (const void *)sta->drv_priv;

		win = READ_ONCE(s->win[ieee80211_get_tid((void *)skb->data)]);
	}
	if (!win)
		info->flags &= ~IEEE80211_TX_CTL_AMPDU;
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_160))
		b67_ac_tx_rates_160(d->wl, sta, info);
	b67_ac_txh_fill(d, sta, skb, slot << B67_AC_FID_SLOT_SHIFT | fifo, win);
	map = dma_map_single(d->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(d->dev, map)) {
		skb_pull(skb, B67_AC_TOE_LEN + B67_AC_TXH_LEN);
		return -ENOMEM;
	}
	epoch = b67_ac_tx_epoch(&q->run, skb, win);
	q->skb[slot] = skb;
	q->map[slot] = map;
	data = b67_ac_desc_bus(d, fifo, slot);
	b67_ac_desc(d, &d->ring[fifo][slot], slot,
		    B67_DMA64_DCTL0_FRAMESTART | B67_DMA64_DCTL0_FRAMEEND |
		    B67_AC_DCTL0_CORE, skb->len, map);
	b67_ac_desc(d, &d->ring[B67_AC_RING_AQM(fifo)][slot], slot,
		    B67_DMA64_DCTL0_FRAMESTART | B67_DMA64_DCTL0_FRAMEEND |
		    B67_DMA64_DCTL0_IRQ | B67_AC_DCTL0_CORE |
		    (epoch ? B67_AC_AQM0_EPOCH : 0) |
		    FIELD_PREP(B67_AC_AQM0_FIFO, fifo) |
		    FIELD_PREP(B67_AC_AQM0_NUMD, 1) |
		    (lower_32_bits(data) & B67_AC_AQM0_SOFPTR),
		    B67_AC_AQM1_LONG | (mpdu & B67_AC_AQM1_LEN),
		    map + B67_AC_TOE_LEN);
	q->head = (slot + 1) % B67_AC_DESCS;
	if (unlikely(READ_ONCE(d->log.recs)))
		b67_ac_log_tx(d, fifo, slot);
	__set_bit(fifo, &d->unrung);
	return 0;
}

/*
 * A frame, of the @group FIFO or of its access category's, to @sta or not.
 * With @more the caller has b67_ac_dma_kick() after its last one.
 */
int b67_ac_dma_tx(struct b67_ac_dma *d, struct ieee80211_sta *sta,
		  struct sk_buff *skb, bool group, bool more)
{
	unsigned int fifo = group ? B67_AC_TX_GROUP : b67_ac_fifo(skb);
	int err;

	/* An injected frame can ask for any */
	if (!b67_ac_tx_rate_ok(&IEEE80211_SKB_CB(skb)->control.rates[0]))
		return -EINVAL;
	if (skb_headroom(skb) < B67_AC_TOE_LEN + B67_AC_TXH_LEN &&
	    pskb_expand_head(skb, B67_AC_TOE_LEN + B67_AC_TXH_LEN, 0,
			     GFP_ATOMIC))
		return -ENOMEM;

	spin_lock_bh(&d->lock);
	err = __b67_ac_dma_tx(d, sta, skb, fifo);
	if (!more)
		__b67_ac_dma_kick(d);
	spin_unlock_bh(&d->lock);
	return err;
}

/* The frames in flight in the FIFO of mac80211's access category @ac */
unsigned int b67_ac_dma_queued(struct b67_ac_dma *d, u8 ac)
{
	unsigned int len;

	spin_lock_bh(&d->lock);
	len = b67_ac_txq_len(&d->txq[B67_AC_TX_FIFOS - 1 - ac]);
	spin_unlock_bh(&d->lock);
	return len;
}

/*
 * The oldest frame of TID @tid that waits for @sta's wake-up, for a PS-Poll,
 * and whether there are @more
 */
struct sk_buff *b67_ac_dma_held(struct ieee80211_sta *sta, u8 tid, bool *more)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	struct sk_buff *skb, *first = NULL;

	*more = false;
	spin_lock_bh(&s->held.lock);
	skb_queue_walk(&s->held, skb) {
		if ((skb->priority & IEEE80211_QOS_CTL_TID_MASK) != tid)
			continue;
		if (first) {
			*more = true;
			break;
		}
		first = skb;
	}
	if (first)
		__skb_unlink(first, &s->held);
	spin_unlock_bh(&s->held.lock);
	return first;
}

bool b67_ac_dma_group_empty(struct b67_ac_dma *d)
{
	const struct b67_ac_txq *q = &d->txq[B67_AC_TX_GROUP];
	bool empty;

	spin_lock_bh(&d->lock);
	empty = q->head == q->tail;
	spin_unlock_bh(&d->lock);
	return empty;
}

/* The frame ID, as in the TX header, of the newest frame of the group FIFO */
u16 b67_ac_dma_group_last(struct b67_ac_dma *d)
{
	const struct b67_ac_txq *q = &d->txq[B67_AC_TX_GROUP];
	unsigned int slot;

	spin_lock_bh(&d->lock);
	slot = (q->head + B67_AC_DESCS - 1) % B67_AC_DESCS;
	spin_unlock_bh(&d->lock);
	return slot << B67_AC_FID_SLOT_SHIFT | B67_AC_TX_GROUP;
}

/*
 * Whether a frame to @sta is in a FIFO of the access categories. Not one that
 * answers a PS-Poll: select 7 would suppress it.
 */
bool b67_ac_dma_sta_queued(struct b67_ac_dma *d, struct ieee80211_sta *sta)
{
	const unsigned int txh = B67_AC_TOE_LEN + B67_AC_TXH_LEN;
	const struct ieee80211_tx_info *info;
	const struct ieee80211_hdr *hdr;
	const struct b67_ac_txq *q;
	unsigned int fifo, slot;
	bool queued = false;

	spin_lock_bh(&d->lock);
	for (fifo = 0; fifo < B67_AC_TX_FIFOS && !queued; fifo++) {
		q = &d->txq[fifo];
		for (slot = q->tail; slot != q->head && !queued;
		     slot = (slot + 1) % B67_AC_DESCS) {
			if (!q->skb[slot])
				continue;
			hdr = (const void *)(q->skb[slot]->data + txh);
			info = IEEE80211_SKB_CB(q->skb[slot]);
			queued = ether_addr_equal(hdr->addr1, sta->addr) &&
				 !(info->flags & IEEE80211_TX_STATUS_EOSP);
		}
	}
	spin_unlock_bh(&d->lock);
	return queued;
}

/* Whether a frame in a FIFO still needs the key of @entry */
bool b67_ac_dma_key_queued(struct b67_ac_dma *d, unsigned int entry)
{
	const struct b67_ac_txq *q;
	const struct b67_ac_txh *h;
	unsigned int fifo, slot;
	bool queued = false;

	spin_lock_bh(&d->lock);
	for (fifo = 0; fifo < B67_AC_TX_FIFOS && !queued; fifo++) {
		q = &d->txq[fifo];
		for (slot = q->tail; slot != q->head && !queued;
		     slot = (slot + 1) % B67_AC_DESCS) {
			if (!q->skb[slot])
				continue;
			h = (const void *)(q->skb[slot]->data + B67_AC_TOE_LEN);
			queued = h->cipher && h->key == entry;
		}
	}
	spin_unlock_bh(&d->lock);
	return queued;
}

static unsigned int b67_ac_txs_tries(const u32 *w, unsigned int rate)
{
	return w[2 + rate / 2] >> 16 * (rate % 2) & 0xff;
}

/*
 * The tries at each rate block, a byte each in words 2 and 3. Of a frame with
 * one block the second count is not of tries (b67_txs_read()).
 */
static void b67_ac_tx_tries(struct ieee80211_tx_info *info, const u32 *w)
{
	struct ieee80211_tx_rate *rates = info->status.rates;
	unsigned int i;

	for (i = 0; i < B67_AC_TX_RATES_MAX && rates[i].idx >= 0; i++) {
		rates[i].count = b67_ac_txs_tries(w, i);
		/* minstrel_ht of v7.2.10 and later does not count a rate with it */
		rates[i].flags &= ~IEEE80211_TX_RC_160_MHZ_WIDTH;
	}
	rates[0].count = max_t(u8, rates[0].count, 1);
	for (; i < IEEE80211_TX_MAX_RATES; i++)
		rates[i].idx = -1;
}

/* Of them those acknowledged, of an A-MPDU */
static unsigned int b67_ac_txs_acked(const u32 *w, unsigned int rate)
{
	return w[2 + rate / 2] >> (16 * (rate % 2) + 8) & 0xff;
}

/*
 * The MPDUs sent and acknowledged at each rate of an A-MPDU to the rate
 * control: mac80211's status of a frame has them of one rate
 */
static void b67_ac_tx_ampdu_rates(struct b67_wl *wl, struct ieee80211_sta *sta,
				  struct sk_buff *skb, const u32 *w)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	/* b67_ac_txh_rates() has cut those that are not in the TX header */
	const bool one_rate = info->control.rates[1].idx < 0;
	struct ieee80211_tx_info rc = {};
	unsigned int i;

	for (i = 0; i < B67_AC_TX_RATES_MAX &&
	     info->control.rates[i].idx >= 0; i++) {
		if (!b67_ac_txs_tries(w, i))
			continue;
		rc.flags = IEEE80211_TX_CTL_AMPDU | IEEE80211_TX_STAT_AMPDU;
		rc.band = info->band;
		rc.status.rates[0] = info->control.rates[i];
		rc.status.rates[0].count = 1;
		rc.status.rates[0].flags &= ~IEEE80211_TX_RC_160_MHZ_WIDTH;
		rc.status.rates[1].idx = -1;
		rc.status.ampdu_len = b67_ac_txs_tries(w, i);
		/* With one rate the second count is of those acknowledged */
		rc.status.ampdu_ack_len = one_rate ? b67_ac_txs_tries(w, 1) :
						     b67_ac_txs_acked(w, i);
		ieee80211_tx_rate_update(wl->hw, sta, &rc);
	}
}

/*
 * An MPDU of a status: by its bit in the block ack's bitmap, words 5 and 6,
 * from the sequence number in word 1 on
 */
static bool b67_ac_txs_mpdu_acked(const u32 *w, struct sk_buff *skb)
{
	const struct ieee80211_hdr *hdr = (const void *)skb->data;
	const u64 bitmap = w[5] | (u64)w[6] << 32;
	u16 ofs = ieee80211_sn_sub(IEEE80211_SEQ_TO_SN(le16_to_cpu(hdr->seq_ctrl)),
				   FIELD_GET(B67_AC_TXS_SSN, w[1]));

	return w[0] & B67_AC_TXS_ACKED && ofs < 64 && bitmap & BIT_ULL(ofs);
}

/*
 * Rates for an MPDU that was lost at all of its rates: one stream and at most
 * MCS 4, but no faster than the last of them, then down. A client that does not
 * get fast frames for some tens of ms gets these. brcmsmac also sends its
 * repeats at a fallback rate (ampdu.c).
 */
static void b67_ac_tx_slow_rates(struct ieee80211_tx_info *info)
{
	static const u8 steps[] = { 4, 2, 1, 0 };
	struct ieee80211_tx_rate *rates = info->control.rates;
	struct ieee80211_tx_rate last = rates[0];
	unsigned int i, n = 0;
	u8 mcs;

	for (i = 1; i < IEEE80211_TX_MAX_RATES && rates[i].idx >= 0; i++)
		last = rates[i];
	if (last.flags & IEEE80211_TX_RC_VHT_MCS)
		mcs = ieee80211_rate_get_vht_mcs(&last);
	else if (last.flags & IEEE80211_TX_RC_MCS)
		mcs = last.idx % 8;
	else
		return;
	last.flags |= IEEE80211_TX_RC_USE_RTS_CTS;
	last.count = 1;
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		if (steps[i] > mcs)
			continue;
		rates[n] = last;
		if (last.flags & IEEE80211_TX_RC_VHT_MCS)
			ieee80211_rate_set_vht(&rates[n], steps[i], 1);
		else
			rates[n].idx = steps[i];
		n++;
	}
	if (n < IEEE80211_TX_MAX_RATES)
		rates[n].idx = -1;
}

/*
 * The lost MPDUs of an A-MPDU in @fifo again, once, before new frames. With
 * no more in flight than the block ack window, the ones before them in the
 * FIFO do not move the station's window past them.
 */
static void b67_ac_tx_ampdu_retry(struct b67_ac_dma *d,
				  struct ieee80211_sta *sta, unsigned int fifo,
				  struct sk_buff_head *done, const u32 *w)
{
	const struct b67_ac_sta *s = (void *)sta->drv_priv;
	const struct ieee80211_key_conf *key;
	struct ieee80211_hdr *hdr;
	struct sk_buff *skb, *tmp;

	spin_lock_bh(&d->lock);
	skb_queue_walk_safe(done, skb, tmp) {
		hdr = (void *)skb->data;
		/* Not with a key that mac80211 has replaced: it may be freed */
		key = IEEE80211_SKB_CB(skb)->control.hw_key;
		if (b67_ac_txs_mpdu_acked(w, skb) ||
		    ieee80211_has_retry(hdr->frame_control) ||
		    (key && key != READ_ONCE(s->ptk)))
			continue;
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_RETRY);
		b67_ac_tx_slow_rates(IEEE80211_SKB_CB(skb));
		if (!__b67_ac_dma_tx(d, sta, skb, fifo))
			__skb_unlink(skb, done);
	}
	__b67_ac_dma_kick(d);
	spin_unlock_bh(&d->lock);
}

/*
 * The data frames of a status that @sta did not get while it sleeps: those
 * that the microcode suppressed (object select 7, ac.c) and those that it sent
 * without an answer. They wait in the station's queue for its wake-up, as the
 * chip's firmware keeps them (trace I): no retry, no block ack request.
 * One that b67_ac_op_release_buffered_frames() sent is the oldest and goes first
 * again. Not mac80211's own answer to a PS-Poll: it waits for the status.
 */
static void b67_ac_tx_hold(struct ieee80211_sta *sta,
			   struct sk_buff_head *done, const u32 *w, bool ampdu)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	struct ieee80211_tx_info *info;
	struct ieee80211_hdr *hdr;
	struct sk_buff *skb, *tmp;

	skb_queue_walk_safe(done, skb, tmp) {
		info = IEEE80211_SKB_CB(skb);
		hdr = (void *)skb->data;
		if ((ampdu ? b67_ac_txs_mpdu_acked(w, skb) :
			     w[0] & B67_AC_TXS_ACKED) ||
		    !ieee80211_is_data_present(hdr->frame_control) ||
		    info->flags &
		    (IEEE80211_TX_CTL_NO_ACK | IEEE80211_TX_CTL_NO_PS_BUFFER))
			continue;
		/* It may have got the frame, and without a block ack window */
		if (!ampdu)
			hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_RETRY);
		__skb_unlink(skb, done);
		if (info->flags & IEEE80211_TX_STATUS_EOSP) {
			info->flags &= ~IEEE80211_TX_STATUS_EOSP;
			hdr->frame_control &=
				~cpu_to_le16(IEEE80211_FCTL_MOREDATA);
			skb_queue_head(&s->held, skb);
			ieee80211_sta_eosp(sta);
		} else {
			skb_queue_tail(&s->held, skb);
		}
		/* For the TIM, and so that its PS-Polls come to the driver */
		ieee80211_sta_set_buffered(sta,
					   skb->priority & IEEE80211_QOS_CTL_TID_MASK,
					   true);
	}
}

/*
 * At @sta's wake-up, before mac80211's frames: the held MPDUs again, in their
 * order and with their sequence numbers, as the chip's firmware posts them
 */
void b67_ac_dma_awake(struct b67_ac_dma *d, struct ieee80211_sta *sta)
{
	struct b67_ac_sta *s = (void *)sta->drv_priv;
	const struct ieee80211_key_conf *key;
	struct sk_buff_head drop;
	struct sk_buff *skb;
	unsigned int fifo;

	__skb_queue_head_init(&drop);
	spin_lock_bh(&d->lock);
	while ((skb = skb_dequeue(&s->held))) {
		fifo = b67_ac_fifo(skb);
		/* Not with a key that mac80211 has replaced: it may be freed */
		key = IEEE80211_SKB_CB(skb)->control.hw_key;
		if ((key && key != READ_ONCE(s->ptk)) ||
		    __b67_ac_dma_tx(d, sta, skb, fifo))
			__skb_queue_tail(&drop, skb);
	}
	__b67_ac_dma_kick(d);
	spin_unlock_bh(&d->lock);
	ieee80211_purge_tx_queue(d->wl->hw, &drop);
}

/*
 * The frames of an A-MPDU. After the last one that is lost mac80211 sends a
 * block ack request, so that the station does not wait for it.
 */
static void b67_ac_tx_ampdu_report(struct sk_buff_head *done, const u32 *w)
{
	struct ieee80211_tx_info *info, *lost = NULL;
	struct sk_buff *skb;

	skb_queue_walk(done, skb) {
		info = IEEE80211_SKB_CB(skb);
		ieee80211_tx_info_clear_status(info);
		if (b67_ac_txs_mpdu_acked(w, skb))
			info->flags |= IEEE80211_TX_STAT_ACK;
		else
			lost = info;
	}
	if (lost)
		lost->flags |= IEEE80211_TX_STAT_AMPDU_NO_BACK;
}

static void b67_ac_tx_report(struct sk_buff *skb, const u32 *w)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

	ieee80211_tx_info_clear_status(info);
	if (info->flags & IEEE80211_TX_CTL_NO_ACK)
		info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
	else if (w[0] & B67_AC_TXS_ACKED)
		info->flags |= IEEE80211_TX_STAT_ACK;
	b67_ac_tx_tries(info, w);
}

/*
 * The frames of a TX status: of an A-MPDU @n in a row from @slot on, else
 * one. The FIFO's tail moves past those that are done.
 */
static void b67_ac_tx_done(struct b67_ac_dma *d, unsigned int fifo,
			   unsigned int slot, unsigned int n, const u32 *w)
{
	struct ieee80211_tx_status status = {};
	struct b67_ac_txq *q = &d->txq[fifo];
	struct ieee80211_tx_info *info;
	struct ieee80211_sta *sta;
	struct sk_buff_head done;
	struct sk_buff *skb;
	bool ampdu, asleep;

	__skb_queue_head_init(&done);
	spin_lock_bh(&d->lock);
	for (; n && q->skb[slot]; n--) {
		skb = q->skb[slot];
		q->skb[slot] = NULL;
		dma_unmap_single(d->dev, q->map[slot], skb->len,
				 DMA_TO_DEVICE);
		skb_pull(skb, B67_AC_TOE_LEN + B67_AC_TXH_LEN);
		__skb_queue_tail(&done, skb);
		slot = (slot + 1) % B67_AC_DESCS;
	}
	while (q->tail != q->head && !q->skb[q->tail]) {
		q->tail = (q->tail + 1) % B67_AC_DESCS;
		q->done++;
	}
	spin_unlock_bh(&d->lock);

	skb = skb_peek(&done);
	if (!skb) {
		dev_warn_ratelimited(&d->wl->core->dev,
				     "TX status of an empty slot: FIFO %u slot %u\n",
				     fifo, slot);
		return;
	}
	info = IEEE80211_SKB_CB(skb);
	ampdu = info->flags & IEEE80211_TX_CTL_AMPDU;
	rcu_read_lock();
	sta = ieee80211_find_sta(info->control.vif,
				 ((struct ieee80211_hdr *)skb->data)->addr1);
	if (sta)
		ieee80211_sta_register_airtime(sta,
					       skb->priority & IEEE80211_QOS_CTL_TID_MASK,
					       FIELD_GET(B67_AC_TXS_TIME, w[7]),
					       0);
	asleep = sta && b67_ac_sta_asleep(sta);
	if (ampdu && sta)
		b67_ac_tx_ampdu_rates(d->wl, sta, skb, w);
	if (asleep)
		b67_ac_tx_hold(sta, &done, w, ampdu);
	else if (ampdu && sta)
		b67_ac_tx_ampdu_retry(d, sta, fifo, &done, w);
	if (ampdu)
		b67_ac_tx_ampdu_report(&done, w);
	else if (!skb_queue_empty(&done))
		b67_ac_tx_report(skb, w);
	status.sta = sta;
	local_bh_disable();
	while ((skb = __skb_dequeue(&done))) {
		status.info = IEEE80211_SKB_CB(skb);
		status.skb = skb;
		ieee80211_tx_status_ext(d->wl->hw, &status);
	}
	local_bh_enable();
	rcu_read_unlock();
	/* Its frames may all be back now: ac.c's object select 7 */
	if (asleep)
		b67_ac_ps_kick(d->wl);
}

/*
 * The TX statuses waiting: each two passes over XMITSTAT_0..3, the first
 * word's bit 0 saying one is there, as rev 42's (b43-next's
 * b43_txstatus_read_ac()) and as efw-full's 36 have them. Then a round for new
 * frames, once for each FIFO that had any.
 */
void b67_ac_dma_txstatus(struct b67_ac_dma *d)
{
	struct b67_wl *wl = d->wl;
	unsigned long pull = 0;
	unsigned int i, fifo;
	u32 w[8];

	for (;;) {
		w[0] = b67_read32(wl, B67_MMIO_XMITSTAT_0);
		/* All ones: the chip does not answer, and this would not end */
		if (!(w[0] & B67_AC_TXS_VALID) || w[0] == U32_MAX)
			break;
		for (i = 1; i < 8; i++)
			w[i] = b67_read32(wl, B67_MMIO_XMITSTAT_0 + 4 * (i % 4));
		if (unlikely(READ_ONCE(d->log.recs)))
			b67_ac_log_txs(d, w);
		fifo = (w[0] >> 16) & B67_AC_FID_FIFO;
		if (fifo >= B67_AC_TXQS)
			continue;
		b67_ac_tx_done(d, fifo,
			       (w[0] >> (16 + B67_AC_FID_SLOT_SHIFT)) %
			       B67_AC_DESCS,
			       max(FIELD_GET(B67_AC_TXS_MPDUS, w[0]), 1), w);
		/* mac80211's multicast queue is one of AC_BE */
		if (fifo == B67_AC_TX_GROUP)
			fifo = B67_AC_TX_FIFOS - 1 - IEEE80211_AC_BE;
		pull |= BIT(fifo);
	}
	for_each_set_bit(fifo, &pull, B67_AC_TX_FIFOS)
		b67_ac_tx_pull(wl, B67_AC_TX_FIFOS - 1 - fifo);
}

/*
 * The PLCP header of a frame. Of an A-MPDU only the first MPDU has one, and
 * all have the same time: the others take that one's. False if none is known.
 */
static bool b67_ac_rx_plcp(struct b67_ac_rxq *q, const u8 *h, const u8 **plcp,
			   u16 phy0)
{
	const u16 time = get_unaligned_le16(h + B67_AC_RXH_TIME);
	const unsigned int ftype = phy0 & B67_AC_PHY0_FTYPE;

	if ((ftype != B67_AC_FTYPE_HT && ftype != B67_AC_FTYPE_VHT) ||
	    b67_plcp_sig_ok(get_unaligned_le32(*plcp) |
			    (u64)get_unaligned_le16(*plcp + 4) << 32)) {
		memcpy(q->plcp, *plcp, B67_AC_PLCP_LEN);
		q->time = time;
		q->plcp_ok = true;
		return true;
	}
	*plcp = q->plcp;
	return q->plcp_ok && q->time == time;
}

/*
 * The rate of a frame from its PLCP, by the format PHY status 0 names. A
 * CCK one has the SIGNAL field of IEEE 802.11 DSSS, the rate in 100 kbit/s,
 * first: 2.4 GHz's rates have CCK's four before OFDM's.
 */
static void b67_ac_rx_rate(const u8 *plcp, u16 phy0,
			   struct ieee80211_rx_status *rs)
{
	static const s8 legacy[16] = {
		[0xB] = 0, [0xF] = 1, [0xA] = 2, [0xE] = 3,
		[0x9] = 4, [0xD] = 5, [0x8] = 6, [0xC] = 7,
	};
	const unsigned int ofdm = rs->band == NL80211_BAND_2GHZ ? 4 : 0;
	u32 a1, a2;

	switch (phy0 & B67_AC_PHY0_FTYPE) {
	case B67_AC_FTYPE_CCK:
		switch (plcp[0]) {
		case 10:
			rs->rate_idx = 0;
			break;
		case 20:
			rs->rate_idx = 1;
			break;
		case 55:
			rs->rate_idx = 2;
			break;
		case 110:
			rs->rate_idx = 3;
			break;
		default:
			/* As a frame without a PLCP: no rate */
			rs->encoding = RX_ENC_HE;
			rs->nss = 1;
			break;
		}
		break;
	case B67_AC_FTYPE_HT:
		rs->encoding = RX_ENC_HT;
		rs->rate_idx = plcp[0] & 0x7f;
		if (plcp[0] & 0x80)
			rs->bw = RATE_INFO_BW_40;
		if (plcp[3] & 0x80)
			rs->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		break;
	case B67_AC_FTYPE_VHT:
		a1 = get_unaligned_le24(plcp);
		a2 = get_unaligned_le24(plcp + 3);
		rs->encoding = RX_ENC_VHT;
		rs->rate_idx = min_t(u8, (a2 >> 4) & 0xf, 9);
		rs->nss = ((a1 >> 10) & 0x7) + 1;
		if ((a1 & 0x3) == 1)
			rs->bw = RATE_INFO_BW_40;
		else if ((a1 & 0x3) == 2)
			rs->bw = RATE_INFO_BW_80;
		else if ((a1 & 0x3) == 3)
			rs->bw = RATE_INFO_BW_160;
		if (a2 & 0x1)
			rs->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		break;
	default:
		rs->rate_idx = ofdm + legacy[plcp[0] & 0xf];
		break;
	}
}

/*
 * The strongest core's RSSI, 2 dB under it: the firmware reports -42 dBm of
 * a frame whose strongest core's byte says -40, whichever core it is
 */
static s8 b67_ac_rx_rssi(const u8 *h)
{
	s8 best = S8_MIN + 2;
	unsigned int c;
	s8 rssi;

	for (c = 0; c < B67_AC_RX_CORES; c++) {
		rssi = h[B67_AC_RXH_RSSI + c];
		/* Rarely over 100: inference, a value under -128 */
		if (rssi <= 0)
			best = max(best, rssi);
	}
	return best - 2;
}

/*
 * The channel of a frame: the primary one, or where a 20 MHz frame was
 * received. On a wider chanspec those of all its 20 MHz channels come in.
 */
static int b67_ac_rx_freq(const u8 *h, u16 phy0,
			  const struct ieee80211_rx_status *rs)
{
	const u16 chanspec = get_unaligned_le16(h + B67_AC_RXH_CHAN);
	unsigned int sb = FIELD_GET(B67_CHANSPEC_SB, chanspec);
	unsigned int width = 20 << b67_chanspec_bw(chanspec);
	unsigned long subbands;

	subbands = h[B67_AC_RXH_SUBBANDS] & GENMASK(width / 20 - 1, 0);
	if (width > 20 && rs->bw == RATE_INFO_BW_20 &&
	    phy0 & B67_AC_PHY0_RSSI && subbands && !(subbands & BIT(sb)))
		sb = __ffs(subbands);
	return ieee80211_channel_to_frequency(chanspec & B67_CHANSPEC_CHAN,
					      rs->band) -
	       (width - 20) / 2 + 20 * sb;
}

static void b67_ac_rx_frame(struct b67_ac_dma *d, struct b67_ac_rxq *q,
			    struct sk_buff *skb)
{
	struct b67_wl *wl = d->wl;
	struct ieee80211_rx_status *rs = IEEE80211_SKB_RXCB(skb);
	const u8 *h = skb->data;
	unsigned int len = skb->len - B67_AC_RXHDR_LEN;
	u16 phy0 = get_unaligned_le16(h + B67_AC_RXH_PHY0);
	u16 s1 = get_unaligned_le16(h + B67_AC_RXH_STATUS1);
	unsigned int pad = s1 & B67_AC_RXS1_PAD ? B67_AC_RX_PAD : 0;
	const struct ieee80211_hdr *hdr;
	const u8 *plcp;

	BUILD_BUG_ON(FIELD_MAX(B67_AC_RXS1_KEY) + 1 != B67_AC_KEYS ||
		     B67_AC_KEYS > B67_RX_KEYS);
	if (len < pad + B67_AC_PLCP_LEN + 10 + FCS_LEN ||
	    !get_unaligned_le16(h + B67_AC_RXH_CHAN)) {
		dev_kfree_skb_any(skb);
		return;
	}
	memset(rs, 0, sizeof(*rs));
	rs->band = b67_chanspec_2g(get_unaligned_le16(h + B67_AC_RXH_CHAN)) ?
		   NL80211_BAND_2GHZ : NL80211_BAND_5GHZ;
	/*
	 * 2.4 GHz never sets the bit; its bytes are valid there, and follow a
	 * second receiver's on channel 1 (board test)
	 */
	if (phy0 & B67_AC_PHY0_RSSI || rs->band == NL80211_BAND_2GHZ)
		rs->signal = b67_ac_rx_rssi(h);
	else
		rs->flag |= RX_FLAG_NO_SIGNAL_VAL;
	if (s1 & B67_AC_RXS1_FCSERR)
		rs->flag |= RX_FLAG_FAILED_FCS_CRC;
	/* mac80211 checks the packet number, and decrypts all other frames */
	if ((s1 & (B67_AC_RXS1_DEC | B67_AC_RXS1_DECERR)) == B67_AC_RXS1_DEC &&
	    test_bit(FIELD_GET(B67_AC_RXS1_KEY, s1), wl->rx_keys))
		rs->flag |= RX_FLAG_DECRYPTED;
	plcp = h + B67_AC_RXHDR_LEN + pad;
	if (b67_ac_rx_plcp(q, h, &plcp, phy0)) {
		b67_ac_rx_rate(plcp, phy0, rs);
	} else {
		/* As b67_plcp_parse(): mac80211 shows no rate */
		rs->encoding = RX_ENC_HE;
		rs->nss = 1;
	}
	rs->freq = b67_ac_rx_freq(h, phy0, rs);
	skb_pull(skb, B67_AC_RXHDR_LEN + pad + B67_AC_PLCP_LEN);
	hdr = (const void *)skb->data;
	if (IS_ENABLED(CONFIG_B43_NEXT_B67_160) &&
	    !(rs->flag & RX_FLAG_FAILED_FCS_CRC) &&
	    ieee80211_is_beacon(hdr->frame_control))
		b67_ac_rx_beacon(wl, hdr->addr3);
	ieee80211_rx_napi(wl->hw, NULL, skb, &d->napi);
}

/*
 * The core takes an A-MSDU apart, as b43's AC cores: each subframe comes as a
 * piece with an RX header and a pad. The first one has the PLCP header and the
 * MPDU's header too, the last one the MIC, the FCS and the only full RX header.
 * Returns the whole MPDU under that header, or NULL without it.
 */
static struct sk_buff *b67_ac_rx_piece(struct b67_ac_rxq *q,
				       struct sk_buff *skb)
{
	const u16 info = get_unaligned_le16(skb->data + B67_AC_RXH_PHY0);
	const bool last = !skb->data[B67_AC_RXH_PIECE];
	struct sk_buff *head = q->amsdu;
	u16 s1;
	int need;

	if (!last && info & B67_AC_RXPC_FIRST) {
		dev_kfree_skb_any(head);
		q->amsdu = skb;
		q->pieces = 1;
		return NULL;
	}
	q->amsdu = NULL;
	if (!head || skb->len < B67_AC_RXHDR_LEN + B67_AC_RX_PAD ||
	    (!last && FIELD_GET(B67_AC_RXPC_NUM, info) != q->pieces))
		goto drop;
	if (last) {
		/* The first piece has no pad with 4 addresses, the last one has */
		s1 = get_unaligned_le16(skb->data + B67_AC_RXH_STATUS1);
		if (!(get_unaligned_le16(head->data + B67_AC_RXH_PHY0) &
		      B67_AC_RXPC_PAD))
			s1 &= ~B67_AC_RXS1_PAD;
		memcpy(head->data, skb->data, B67_AC_RXHDR_LEN);
		put_unaligned_le16(s1, head->data + B67_AC_RXH_STATUS1);
	}
	skb_pull(skb, B67_AC_RXHDR_LEN + B67_AC_RX_PAD);
	need = skb->len - skb_tailroom(head);
	if (need > 0 && pskb_expand_head(head, 0, need, GFP_ATOMIC))
		goto drop;
	skb_put_data(head, skb->data, skb->len);
	dev_kfree_skb_any(skb);
	if (last)
		return head;
	q->amsdu = head;
	q->pieces++;
	return NULL;

drop:
	dev_kfree_skb_any(head);
	dev_kfree_skb_any(skb);
	return NULL;
}

/* A buffer the engine filled: its frame, or a piece of one */
static void b67_ac_rx_take(struct b67_ac_dma *d, struct b67_ac_rxq *q,
			   struct sk_buff *skb)
{
	const u8 *h = skb->data;
	unsigned int len = get_unaligned_le16(h);

	if (!len)
		dev_warn_once(&d->wl->core->dev,
			      "RX buffer that the chip did not touch: dropped\n");
	if (!len || B67_AC_RXHDR_LEN + len > B67_AC_RX_BUF) {
		dev_kfree_skb_any(skb);
		return;
	}
	skb_put(skb, B67_AC_RXHDR_LEN + len);
	if (h[B67_AC_RXH_PIECE] ||
	    get_unaligned_le16(h + B67_AC_RXH_STATUS2) & B67_AC_RXS2_AMSDU)
		skb = b67_ac_rx_piece(q, skb);
	if (skb)
		b67_ac_rx_frame(d, q, skb);
}

static unsigned int b67_ac_rx_cur(struct b67_ac_dma *d, unsigned int f)
{
	u32 base = lower_32_bits(b67_ac_desc_bus(d, B67_AC_RING_RX(f), 0));
	u32 status = b67_read32(d->wl, B67_MMIO_RCV(f) + B67_DMA64_RXSTATUS);

	/* The chip does not answer: no new frame */
	if (status == U32_MAX)
		return d->rxq[f].next;
	return ((status - base) & B67_AC_RXSTAT_CD) /
	       sizeof(struct b67_dmadesc64);
}

/* Frames received and not taken, or sent without their TX status yet */
bool b67_ac_dma_pending(struct b67_ac_dma *d)
{
	bool tx = false;
	unsigned int f;

	for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++)
		if (B67_AC_RX_FIFOS & BIT(f) &&
		    b67_ac_rx_cur(d, f) != d->rxq[f].next)
			return true;
	spin_lock_bh(&d->lock);
	for (f = 0; f < B67_AC_TX_FIFOS; f++)
		tx |= d->txq[f].head != d->txq[f].tail;
	spin_unlock_bh(&d->lock);
	return tx;
}

/*
 * At each tick of the watchdog: whether a receive FIFO has stopped. Its engine
 * takes no frame for some ticks, though a buffer is posted, and since then the
 * MAC has lost frames of this FIFO.
 */
bool b67_ac_dma_rx_dead(struct b67_ac_dma *d)
{
	unsigned int f, cur;
	bool dead = false;
	u16 lost;

	for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++) {
		struct b67_ac_rxq *q = &d->rxq[f];

		if (!(B67_AC_RX_FIFOS & BIT(f)))
			continue;
		cur = b67_ac_rx_cur(d, f);
		lost = b67_shm_read16(d->wl, B67_SHM_SHARED,
				      f ? B67_AC_SH_RX2_LOST :
					  B67_AC_SH_RX0_LOST);
		if (cur != q->seen ||
		    cur == (q->next + B67_AC_RX_POSTED) % B67_AC_DESCS) {
			q->seen = cur;
			q->stood = 0;
			q->lost = lost;
			continue;
		}
		if (++q->stood >= B67_AC_RX_DEAD_TICKS &&
		    (u16)(lost - q->lost) >= B67_AC_RX_DEAD_LOST)
			dead = true;
	}
	return dead;
}

/*
 * At each tick of the watchdog: the FIFO whose oldest frame has waited for its
 * TX status for the most ticks. Not counted: a FIFO while one of a higher
 * access category is busy, which may take all the airtime, and without
 * @beacons the group FIFO, whose frames go out after one.
 */
void b67_ac_dma_stall(struct b67_ac_dma *d, bool beacons,
		      struct b67_ac_stall *s)
{
	bool higher = false;
	struct b67_ac_txq *q;
	unsigned int f;

	memset(s, 0, sizeof(*s));
	spin_lock_bh(&d->lock);
	for (f = B67_AC_TXQS; f--;) {
		const bool may_wait = f == B67_AC_TX_GROUP ? !beacons : higher;
		bool waits, moved;

		q = &d->txq[f];
		waits = q->head != q->tail;
		moved = q->done != q->seen;
		q->seen = q->done;
		if (waits && !moved && !may_wait)
			q->stuck++;
		else
			q->stuck = 0;
		if (f != B67_AC_TX_GROUP && waits && moved)
			higher = true;
		if (q->stuck > s->ticks) {
			s->ticks = q->stuck;
			s->fifo = f;
		}
	}
	if (s->ticks) {
		q = &d->txq[s->fifo];
		s->head = q->head;
		s->tail = q->tail;
		s->fc = get_unaligned_le16(q->skb[q->tail]->data +
					   B67_AC_TOE_LEN + B67_AC_TXH_LEN);
		b67_write32(d->wl, B67_MMIO_INDQSEL, s->fifo);
		s->aqm = ((b67_read32(d->wl, B67_MMIO_AQM + B67_DMA64_TXSTATUS) -
			   lower_32_bits(b67_ac_desc_bus(d, B67_AC_RING_AQM(s->fifo), 0))) &
			  B67_AC_RXSTAT_CD) / sizeof(struct b67_dmadesc64);
	}
	spin_unlock_bh(&d->lock);
}

/*
 * Each receive FIFO's frames up to its current descriptor; B67_AC_RX_POSTED
 * buffers stay posted from the next one on. Without a new buffer a frame is
 * dropped, and its own buffer goes back, still mapped. The NAPI is only for
 * GRO, which merges the packets of a batch.
 */
void b67_ac_dma_rx(struct b67_ac_dma *d)
{
	struct b67_wl *wl = d->wl;
	unsigned int f, cur, n;
	u16 rcv;

	local_bh_disable();
	napi_schedule_prep(&d->napi);
	for (f = 0; f < B67_LMAC_RX_FIFOS_MAX; f++) {
		struct b67_ac_rxq *q = &d->rxq[f];

		if (!(B67_AC_RX_FIFOS & BIT(f)))
			continue;
		rcv = B67_MMIO_RCV(f);
		cur = b67_ac_rx_cur(d, f);
		for (n = 0; q->next != cur && n < B67_AC_DESCS; n++) {
			unsigned int i = q->next;
			unsigned int j = (i + B67_AC_RX_POSTED) % B67_AC_DESCS;
			struct sk_buff *skb = q->skb[i];

			q->skb[i] = NULL;
			q->next = (i + 1) % B67_AC_DESCS;
			if (b67_ac_rx_refill(d, f, j)) {
				dma_sync_single_for_cpu(d->dev, q->map[i],
							B67_AC_RXHDR_LEN,
							DMA_FROM_DEVICE);
				b67_ac_rx_poison(skb);
				dma_sync_single_for_device(d->dev, q->map[i],
							   B67_AC_RXHDR_LEN,
							   DMA_FROM_DEVICE);
				b67_ac_rx_post(d, f, j, skb, q->map[i]);
				continue;
			}
			dma_unmap_single(d->dev, q->map[i], B67_AC_RX_BUF,
					 DMA_FROM_DEVICE);
			b67_ac_rx_take(d, q, skb);
		}
		if (n)
			b67_write32(wl, rcv + B67_DMA64_RXINDEX,
				    lower_32_bits(b67_ac_desc_bus(d,
					B67_AC_RING_RX(f),
					(q->next + B67_AC_RX_POSTED) %
					B67_AC_DESCS)));
	}
	napi_complete_done(&d->napi, 0);
	local_bh_enable();
}

/* The records a read of b67_txlog took, then the drops after them */
struct b67_ac_log_snap {
	unsigned int n;
	unsigned int dropped;
	struct b67_ac_log_rec recs[];
};

static const char * const b67_ac_log_reason[] = {
	"ok", "noram", "flen", "fc", "split",
};

static void b67_ac_log_show_tx(struct seq_file *s,
			       const struct b67_ac_log_rec *r)
{
	const u8 *b = r->tx.bytes;
	unsigned int i;

	seq_printf(s, "# txd: xmt q%02u %04x: %08x %08x %08x %08x\n",
		   r->fifo, r->tx.addr[0] & 0xffff, r->tx.desc[0][0],
		   r->tx.desc[0][1], r->tx.desc[0][2], r->tx.desc[0][3]);
	seq_printf(s, "# txcopy: %u bytes, %s, flen %u, mpdu %d, fc %04x hdr %u, desc %08x\n",
		   r->len, b67_ac_log_reason[r->reason],
		   get_unaligned_le16(b + B67_AC_TOE_LEN +
				      offsetof(struct b67_ac_txh, frame_len)),
		   r->tx.mpdu, r->tx.fc_hdr & 0xffff, r->tx.fc_hdr >> 16,
		   r->tx.addr[0]);
	for (i = 0; i < r->len; i += 16)
		seq_printf(s, "# txbytes: +%03x %16ph\n", i, b + i);
	seq_printf(s, "# txd: aqm q%02u %04x: %08x %08x %08x %08x\n",
		   r->fifo, r->tx.addr[1] & 0xffff, r->tx.desc[1][0],
		   r->tx.desc[1][1], r->tx.desc[1][2], r->tx.desc[1][3]);
}

/* As b43trace mmio2ops --txstatus, with b67_ac_dma_txstatus()'s fields */
static void b67_ac_log_show_txs(struct seq_file *s, const u32 *w)
{
	u16 fid = w[0] >> 16;

	seq_printf(s, "# txstatus: fid %04x q %u idx %u mpdus %lu acked %u ssn %lu tries %u/%u/%u/%u ackd %u/%u/%u/%u; %08x %08x %08x %08x %08x %08x %08x %08x\n",
		   fid, fid & B67_AC_FID_FIFO, fid >> B67_AC_FID_SLOT_SHIFT,
		   FIELD_GET(B67_AC_TXS_MPDUS, w[0]),
		   !!(w[0] & B67_AC_TXS_ACKED), FIELD_GET(B67_AC_TXS_SSN, w[1]),
		   b67_ac_txs_tries(w, 0), b67_ac_txs_tries(w, 1),
		   b67_ac_txs_tries(w, 2), b67_ac_txs_tries(w, 3),
		   b67_ac_txs_acked(w, 0), b67_ac_txs_acked(w, 1),
		   b67_ac_txs_acked(w, 2), b67_ac_txs_acked(w, 3),
		   w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
}

static int b67_ac_log_show(struct seq_file *s, void *v)
{
	const struct b67_ac_log_snap *snap = s->private;
	const struct b67_ac_log_rec *r = v;

	if (r == &snap->recs[snap->n]) {
		seq_printf(s, "# gap: %u dropped\n", snap->dropped);
		return 0;
	}
	if (r->kind == B67_AC_LOG_GAP) {
		seq_printf(s, "# gap: %u dropped\n", r->dropped);
		return 0;
	}
	seq_printf(s, "# ktime: %llu\n", r->ns);
	if (r->kind == B67_AC_LOG_TX)
		b67_ac_log_show_tx(s, r);
	else
		b67_ac_log_show_txs(s, r->txs);
	return 0;
}

/* The records, then a line of the drops after them if there were any */
static void *b67_ac_log_start(struct seq_file *s, loff_t *pos)
{
	struct b67_ac_log_snap *snap = s->private;

	if (*pos < snap->n + !!snap->dropped)
		return &snap->recs[*pos];
	return NULL;
}

static void *b67_ac_log_next(struct seq_file *s, void *v, loff_t *pos)
{
	++*pos;
	return b67_ac_log_start(s, pos);
}

static void b67_ac_log_stop(struct seq_file *s, void *v)
{
}

static const struct seq_operations b67_ac_log_seq = {
	.start = b67_ac_log_start,
	.next = b67_ac_log_next,
	.stop = b67_ac_log_stop,
	.show = b67_ac_log_show,
};

/* Takes the records kept, a batch at a time under the lock */
static int b67_ac_log_open(struct inode *inode, struct file *file)
{
	struct b67_ac_dma *d = inode->i_private;
	struct b67_ac_log *l = &d->log;
	struct b67_ac_log_snap *snap;
	unsigned int max, k, i;
	int err;

	spin_lock_bh(&l->lock);
	max = l->n;
	spin_unlock_bh(&l->lock);
	/* One more for the line of the drops */
	snap = kvzalloc(struct_size(snap, recs, max + 1), GFP_KERNEL);
	if (!snap)
		return -ENOMEM;
	do {
		spin_lock_bh(&l->lock);
		k = l->recs ? min3(l->n, max - snap->n, B67_AC_LOG_BATCH) : 0;
		for (i = 0; i < k; i++) {
			snap->n++;
			snap->recs[snap->n - 1] = l->recs[l->first];
			l->first = (l->first + 1) % l->max;
		}
		l->n -= k;
		/* Drops come after all records kept: see b67_ac_log_rec() */
		if (!l->n) {
			snap->dropped += l->dropped;
			l->dropped = 0;
		}
		spin_unlock_bh(&l->lock);
	} while (k == B67_AC_LOG_BATCH);
	err = seq_open(file, &b67_ac_log_seq);
	if (err) {
		kvfree(snap);
		return err;
	}
	((struct seq_file *)file->private_data)->private = snap;
	return 0;
}

static int b67_ac_log_release(struct inode *inode, struct file *file)
{
	kvfree(((struct seq_file *)file->private_data)->private);
	return seq_release(inode, file);
}

/* A new ring of that many records, empty; 0 turns the log off */
static ssize_t b67_ac_log_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct b67_ac_dma *d = file_inode(file)->i_private;
	struct b67_ac_log_rec *recs = NULL, *old;
	unsigned int max;
	int err;

	err = kstrtouint_from_user(ubuf, count, 0, &max);
	if (err)
		return err;
	if (max > B67_AC_LOG_MAX)
		return -EINVAL;
	if (max) {
		recs = kvcalloc(max, sizeof(*recs), GFP_KERNEL);
		if (!recs)
			return -ENOMEM;
	}
	spin_lock_bh(&d->log.lock);
	old = d->log.recs;
	WRITE_ONCE(d->log.recs, recs);
	d->log.max = max;
	d->log.first = 0;
	d->log.n = 0;
	d->log.dropped = 0;
	spin_unlock_bh(&d->log.lock);
	kvfree(old);
	return count;
}

static const struct file_operations b67_ac_log_fops = {
	.owner = THIS_MODULE,
	.open = b67_ac_log_open,
	.read = seq_read,
	.write = b67_ac_log_write,
	.llseek = seq_lseek,
	.release = b67_ac_log_release,
};

/*
 * b67_txlog in the wiphy's directory. Write: the ring's records (1 to 65536),
 * which starts the log anew, or 0, which stops it (the default). Read: the
 * records since the last read, which takes them.
 */
void b67_ac_dma_debugfs(struct b67_ac_dma *d, struct dentry *dir)
{
	debugfs_create_file("b67_txlog", 0600, dir, d, &b67_ac_log_fops);
}
